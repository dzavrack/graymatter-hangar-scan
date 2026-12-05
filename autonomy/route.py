"""Routes and scan order (AUTONOMY: sensor-built maps only).

Floor robot: views that share (almost) the same base spot become one STOP (the arm does several
  views without the base moving). Stops are ordered nearest-neighbour + 2-opt (classic travelling-
  salesman heuristics), and the robot drives between them on a floor grid (0.5 m cells) that only
  contains cells proven clear by the maps (Dijkstra shortest path around the landing gear etc.).
Crane head: stops are ordered in bands along the bridge (x), back and forth along the trolley (y),
  because the bridge is the slowest axis. A move whose straight path is not proven clear goes
  up to the top height first ("lift, travel, lower")."""
import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.csgraph import dijkstra
from sim.robots import CraneHead

FLOOR_CELL = 0.5                 # m
ROBOT_R = 0.50 + 0.10            # MiR250 half-diagonal + margin (m)
X_RANGE, Y_RANGE = (-39.5, 39.5), (-35.5, 35.5)


def group_stops(views, key, tol):
    """Group consecutive-in-space views with the same robot spot. key(v) -> position vector."""
    stops = []
    for k, v in enumerate(views):
        p = key(v)
        for s in stops:
            if np.all(np.abs(s["pos"] - p) <= tol): s["views"].append(k); break
        else: stops.append(dict(pos=p, views=[k]))
    return stops


def order_tsp(points, start, passes=20):
    """Nearest-neighbour tour from 'start', then 2-opt improvement (straight-line distances).
    2-opt: if reversing a stretch of the tour makes it shorter (removes a crossing), do it."""
    n = len(points)
    if n == 0: return []
    left = list(range(n)); cur = np.asarray(start, float); tour = []
    while left:
        d = np.linalg.norm(points[left] - cur, axis=1); i = left.pop(int(np.argmin(d))); tour.append(i); cur = points[i]
    tour = np.array(tour)
    for _ in range(passes):
        P = np.vstack([start, points[tour]]); improved = False
        for a in range(0, n - 1):
            b = np.arange(a + 2, n + 1)                               # second edge (b, b+1); b = n means "open end"
            nxt = np.minimum(b + 1, n)
            d0 = np.linalg.norm(P[a] - P[a + 1]) + np.where(b < n, np.linalg.norm(P[b] - P[nxt], axis=1), 0)
            d1 = np.linalg.norm(P[a] - P[b], axis=1) + np.where(b < n, np.linalg.norm(P[a + 1] - P[nxt], axis=1), 0)
            k = int(np.argmin(d1 - d0))
            if d1[k] < d0[k] - 1e-6:
                bb = b[k]; tour[a:bb] = tour[a:bb][::-1].copy(); P = np.vstack([start, points[tour]]); improved = True
        if not improved: break
    return list(tour)


class FloorGraph:
    """Grid of floor cells the base can occupy (proven clear between 0.4 and 1.4 m height)."""
    def __init__(self, occ, hangar):
        xs = np.arange(X_RANGE[0], X_RANGE[1] + 1e-9, FLOOR_CELL); ys = np.arange(Y_RANGE[0], Y_RANGE[1] + 1e-9, FLOOR_CELL)
        X, Y = np.meshgrid(xs, ys, indexing="ij"); self.xs, self.ys = xs, ys
        ok = np.ones(X.shape, bool)
        for z in (0.4, 0.9, 1.4):                                     # base, column, folded arm
            p = np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1)
            c = np.minimum(occ.clearance(p, ignore_below_z=0.3), hangar(p))
            ok &= (c > ROBOT_R).reshape(X.shape)
        ok &= ~((X > 35.0) & (Y > 24.5))                              # stair tower footprint
        self.ok = ok; self.shape = ok.shape
        idx = np.arange(ok.size).reshape(ok.shape); rows, cols, w = [], [], []
        n0, n1 = ok.shape
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):              # 8-connected grid (each pair once)
            A = idx[0:n0 - di, max(0, -dj):n1 - max(0, dj)]
            B = idx[di:n0, max(0, dj):n1 - max(0, -dj)]
            m = ok.ravel()[A.ravel()] & ok.ravel()[B.ravel()]
            rows += list(A.ravel()[m]); cols += list(B.ravel()[m]); w += [FLOOR_CELL * np.hypot(di, dj)] * int(m.sum())
        self.G = coo_matrix((w + w, (rows + cols, cols + rows)), shape=(ok.size, ok.size)).tocsr()
        self.G0, self.ok0 = self.G, self.ok                           # graph with no carts parked

    def set_avoid(self, xy, r):
        """Mark circles (parked tracker carts this round) as no-go for the base (D24 / V8).
        r already includes the robot's own half-width. Pass an empty list to clear."""
        xy = np.asarray(xy, float).reshape(-1, 2)
        if len(xy) == 0: self.G, self.ok = self.G0, self.ok0; return
        X, Y = np.meshgrid(self.xs, self.ys, indexing="ij")
        blocked = np.zeros(self.ok0.shape, bool)
        for c in xy: blocked |= np.hypot(X - c[0], Y - c[1]) < r       # every cell within r of a cart
        keep = (~blocked).ravel().astype(float)
        D = diags(keep)                                               # zero the rows+columns of blocked cells
        self.G = (D @ self.G0 @ D).tocsr(); self.G.eliminate_zeros(); self.ok = self.ok0 & ~blocked

    def node(self, xy):
        """Nearest traversable cell to xy (the robot backs in the last bit at a crawl)."""
        i, j = np.round((np.asarray(xy) - [X_RANGE[0], Y_RANGE[0]]) / FLOOR_CELL).astype(int)
        i, j = np.clip(i, 0, self.shape[0] - 1), np.clip(j, 0, self.shape[1] - 1)
        if self.ok[i, j]: return i * self.shape[1] + j, 0.0
        I, J = np.nonzero(self.ok); d = np.hypot(I - i, J - j); k = int(np.argmin(d))
        return I[k] * self.shape[1] + J[k], float(d[k] * FLOOR_CELL)

    def path(self, a, b):
        """Shortest drive from a to b (xy). Returns (length m, polyline points, ok)."""
        na, ea = self.node(a); nb, eb = self.node(b)
        dist, pred = dijkstra(self.G, indices=na, return_predecessors=True)
        if not np.isfinite(dist[nb]): return np.hypot(*(np.asarray(b) - a)) * 1.5, np.array([a, b]), False
        pts, k = [], nb
        while k != na and k >= 0: pts.append(k); k = pred[k]
        pts.append(na); pts = pts[::-1]
        poly = np.array([[self.xs[p // self.shape[1]], self.ys[p % self.shape[1]]] for p in pts])
        poly = np.vstack([a, poly, b])
        return float(dist[nb]) + ea + eb, poly, True


def order_crane(stops, start):
    """Bands along x (bridge), serpentine in y (trolley), starting near 'start'."""
    if not stops: return []
    P = np.array([s["pos"] for s in stops]); band = np.floor((P[:, 0] - P[:, 0].min()) / 3.0).astype(int)
    order = []
    bands = sorted(set(band), key=lambda b: abs(P[band == b, 0].mean() - start[0]))   # nearest band first...
    bands = sorted(bands) if bands[0] == min(bands) else sorted(bands, reverse=True)  # ...then sweep one way
    for k, b in enumerate(bands):
        idx = np.nonzero(band == b)[0]; idx = idx[np.argsort(P[idx, 1] * (1 if k % 2 == 0 else -1))]
        order += list(idx)
    return order


def crane_move(occ, a, b):
    """Time for the crane head to go from frame position a to b (x, y, z). Straight if the swept
    path is proven clear; otherwise the FASTEST clear detour among (B36, Sat 9:30 AM):
      - L-shapes at the same height (bridge first or trolley first), or a parallel path 2-4 m to either side:
        slip around a wing edge or an engine;
      - down-across-up (1 m / 3 m below the lower end): pass UNDER a wing edge;
      - up-across-down (1 m / 3 m above the higher end, then the top).
    v1 only went up, and under a wing "up" is blocked, so it fell straight to the top: ~100 s each, 51 times
    on the 787 (1.25 h of a 6.5 h scan) - and that top path was not even checked. Every leg is now checked;
    if nothing is proven clear the move goes over the top and is counted. Returns (time s, detour flag)."""
    # Clearance needed along the way (B36 v2): 0.75 m for the frame and 0.5 m for the folded arm, but never more
    # than the stops themselves have (minus 5 cm), with a floor of 25 / 20 cm. Stops are already proven safe with
    # the full robot model; v1 demanded more in transit than at the stops, so under a wing EVERY path "failed"
    # at its first point and 47 moves still went over the top unchecked.
    a, b = tuple(map(float, a)), tuple(map(float, b)); ends = np.array([a, b], float)
    thr_f = float(np.clip(occ.clearance(ends - [0, 0, 0.3]).min() - 0.05, 0.25, 0.75))
    thr_a = float(np.clip(occ.clearance(ends - [0, 0, 1.0]).min() - 0.05, 0.20, 0.50))
    def clear(p, q):
        s = np.linspace(0, 1, max(2, int(np.linalg.norm(np.subtract(q, p)) / 0.25)))[:, None]
        seg = np.asarray(p, float) + s * np.subtract(q, p)
        return occ.clearance(seg - [0, 0, 0.3]).min() > thr_f and occ.clearance(seg - [0, 0, 1.0]).min() > thr_a   # frame, folded arm
    def t(path): return sum(CraneHead(*path[k]).move_time(*path[k + 1]) for k in range(len(path) - 1))
    if clear(a, b): return CraneHead(*a).move_time(*b), False
    zlo, zhi = min(a[2], b[2]), max(a[2], b[2]); Z0, Z1 = CraneHead.Z_MIN, CraneHead.Z_MAX
    paths = [[a, (b[0], a[1], a[2]), b], [a, (a[0], b[1], a[2]), b]]            # L-shapes (bridge first / trolley first)
    for off in (2.0, -2.0, 4.0, -4.0):                                            # sideways around (e.g. an engine under a wing)
        paths.append([a, (a[0], a[1] + off, a[2]), (b[0], b[1] + off, b[2]), b])
        paths.append([a, (a[0] + off, a[1], a[2]), (b[0] + off, b[1], b[2]), b])
    for zs in (zlo - 1.0, zlo - 3.0, zhi + 1.0, zhi + 3.0, Z1):                     # under, then over
        zs = float(np.clip(zs, Z0, Z1)); paths.append([a, (a[0], a[1], zs), (b[0], b[1], zs), b])
    best = None
    for pth in paths:                                                             # fastest path whose every leg is clear
        if all(clear(pth[k], pth[k + 1]) for k in range(len(pth) - 1)):
            tp = t(pth); best = tp if best is None or tp < best else best
    if best is not None: return best, True
    crane_move.unverified = getattr(crane_move, "unverified", 0) + 1            # counted in the log (should stay 0)
    return t(paths[-1]), True
