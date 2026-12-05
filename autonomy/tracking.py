"""Laser-tracker cart stations (AUTONOMY: sensor-built maps only).

Each scanner's views are taken in a fixed order. A tracker must, for every capture, be
  - parked on proven-clear floor with headroom,
  - within 30 m of the scanner's T-Mac (Leica 6-DOF range),
  - with a line of sight that crosses only proven-FREE space (unknown = blocked).
Greedy blocks: from the current view, keep the set of stations that see it, and extend the
block view by view while at least one station still sees all of them. Then park at the
surviving station closest to where the cart already is, and start the next block."""
import numpy as np
from scipy.spatial import cKDTree
from autonomy.occupancy import FREE

HEAD_Z, RANGE, R_CART = 1.6, 30.0, 0.40          # tracker height (m), T-Mac range (m), cart radius (m)
STATION_GRID = 2.0                                # candidate spacing (m)
LOCATE_S = 45.0                                   # ASSUMED: re-locate on >= 3 reflector nests after parking (s)


def candidate_stations(occ, hangar):
    xs = np.arange(-38, 38.1, STATION_GRID); ys = np.arange(-34, 34.1, STATION_GRID)
    X, Y = np.meshgrid(xs, ys, indexing="ij"); S = np.stack([X.ravel(), Y.ravel()], 1)
    ok = ~((S[:, 0] > 35.0) & (S[:, 1] > 24.5))                       # stair tower
    for z in (0.5, 1.0, 1.6):
        p = np.c_[S, np.full(len(S), z)]
        ok &= np.minimum(occ.clearance(p, ignore_below_z=0.3), hangar(p)) > R_CART + 0.3
    head = np.c_[S, np.full(len(S), 1.95)]
    ok &= occ.state_at(head) == FREE                                  # headroom above the tracker
    return S[ok]


def sees(occ, hangar, stations, target, step=0.2, end_skip=0.4):
    """Which stations have a proven-clear line of sight to 'target' within range."""
    H = np.c_[stations, np.full(len(stations), HEAD_Z)]
    v = target - H; d = np.linalg.norm(v, axis=1); ok = d <= RANGE
    if not ok.any(): return ok
    n = int(RANGE / step)
    f = np.linspace(0, 1, n)[None, :, None]                           # sample points along each line
    pts = H[ok, None, :] + f * v[ok, None, :]
    keep_s = (f[0, :, 0][None, :] * d[ok, None]) < (d[ok, None] - end_skip)   # ignore the last 40 cm (the probe itself)
    flat = pts.reshape(-1, 3)
    clear = (occ.state_at(flat) == FREE).reshape(pts.shape[:2]) | ~keep_s
    clear &= (hangar(flat) > 0.05).reshape(pts.shape[:2]) | ~keep_s
    res = np.zeros(len(stations), bool); res[np.nonzero(ok)[0]] = clear.all(1)
    return res


def keep_out_mask(stations, keep_out):
    """True for stations OUTSIDE every keep-out circle. keep_out: list of (xy array (n,2), radius m)."""
    ok = np.ones(len(stations), bool)
    for xy, r in keep_out or []:
        xy = np.asarray(xy, float).reshape(-1, 2)
        if len(xy): ok &= cKDTree(xy).query(stations, distance_upper_bound=r)[0] > r   # no centre within r
    return ok


def plan_blocks(occ, hangar, stations, targets, start_xy, keep_out=None):
    """targets: T-Mac positions in capture order. Returns list of blocks (station xy, first, last)
    and indices of targets no station can see.
    keep_out (D24): circles where this cart may NOT park - around every floor-robot stop and low
    crane stop (arm sweep), the charger, and the other cart's stations - so the machines never share floor."""
    stations = stations[keep_out_mask(stations, keep_out)]                # drop stations inside a keep-out circle
    blocks, lost, i, cur = [], [], 0, np.asarray(start_xy, float)
    while i < len(targets):
        surv = sees(occ, hangar, stations, targets[i])
        if not surv.any(): lost.append(i); i += 1; continue
        j = i
        while j + 1 < len(targets):
            nxt = surv & sees_subset(occ, hangar, stations, surv, targets[j + 1])
            if not nxt.any(): break
            surv = nxt; j += 1
        cand = stations[surv]; k = int(np.argmin(np.linalg.norm(cand - cur, axis=1)))
        blocks.append((cand[k], i, j)); cur = cand[k]; i = j + 1
    return blocks, lost


def sees_subset(occ, hangar, stations, mask, target):
    out = np.zeros(len(stations), bool); idx = np.nonzero(mask)[0]
    if len(idx): out[idx] = sees(occ, hangar, stations[idx], target)
    return out
