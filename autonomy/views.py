"""Viewpoint planning (AUTONOMY): where should the Zivid be to see every surface patch?

1. Candidates: for a subset of patches, put the camera on the patch normal at a standoff
   (prefer 1.8 m: bigger footprint; fall back to 1.3 m, then 1.0 m if the space is not free),
   looking back at the patch.
2. Coverage: which patches does each candidate see? A patch counts as seen if it lies inside
   the camera's field of view, within the working distance, at an incidence <= 60 deg.
   (Occlusion is NOT checked here; gaps it causes are found from real captures and re-planned.)
3. Greedy set cover: repeatedly take the candidate that sees the most not-yet-seen patches.
   Greedy is within a known factor (ln n) of optimal and fast; the ILP used for the lidars
   would be far too slow for thousands of views.
"""
import numpy as np
import open3d as o3d

STANDOFFS = (2.2, 1.8, 1.3, 1.0)   # m, tried in this order. 2.2 m (added Fri 1:45 PM): ~50% more area per picture than 1.8 m;
                                   #   Zivid noise rises to ~0.9 mm (sim), still far inside 3 mm (Decision D20)
D_MIN, D_MAX = 0.8, 2.7            # Zivid 2+ MR130 working distance (m)
FOV_MARGIN = 0.8                   # plan with the central 80% of the image only (Fri 1:55 PM): neighbouring captures
                                   #   then overlap, so no thin unimaged strips are left between them (Decision D20)
HALF_FOV = np.arctan([FOV_MARGIN * 0.79 / 2 / 1.3, FOV_MARGIN * 0.66 / 2 / 1.3])   # half field of view used for planning (rad)
MAX_INC = np.radians(60)           # steepest angle at which a patch still counts as covered
CAND_CELL = 0.6                    # one candidate per 0.6 m of surface
CAM_ZMIN = 0.25                    # lowest camera centre (m) (B39, Sat: was 0.4; an I-beam's side channels sit 2-38 cm up). Arm/camera floor gap checked in reach.py
CLEAR_CAM = 0.35                   # camera must be this far (m) from anything not proven free
UNDER_CAM_Z, UNDER_MAX = 2.2, 2.6  # undersides: camera height for the floor robot, longest standoff (m)
FLOOR_CAM_Z = 2.5                  # highest camera position the floor robot reaches comfortably (m)
OBLIQUE = True                     # also try angled views from beside an edge for high undersides (Step 9b)


def candidates(P, Nrm, occ, hangar_dist):
    """Camera positions/directions in proven-free space in front of the surface."""
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); pc.normals = o3d.utility.Vector3dVector(Nrm)
    sub = pc.voxel_down_sample(CAND_CELL)
    S, N = np.asarray(sub.points), np.asarray(sub.normals); N = N / np.linalg.norm(N, axis=1, keepdims=True)
    cams, dirs, stand = [], [], []
    todo = np.ones(len(S), bool)
    # Undersides (normal pointing down, e.g. wing/belly): put the camera at floor-robot height
    # (z = 2.2 m) straight along the normal if that is within the working distance.
    down = N[:, 2] < -0.5
    s_up = np.where(down, (S[:, 2] - UNDER_CAM_Z) / np.maximum(-N[:, 2], 1e-6), -1)
    c = S + N * s_up[:, None]
    ok = down & (s_up >= 1.0) & (s_up <= UNDER_MAX) & (occ.clearance(c) > CLEAR_CAM) & (hangar_dist(c) > CLEAR_CAM)
    cams.append(c[ok]); dirs.append(-N[ok]); stand.append(s_up[ok]); todo &= ~ok
    # Floor robot first (Fri 4:45 PM, found with try_object on a 1.5 m box): if the camera can sit at
    # floor-robot height (<= 2.5 m) at ANY standoff, use the longest such standoff. Otherwise the 2.2 m
    # default puts the camera above a low object's top out of the floor robot's reach, and the slow
    # crane is sent for something the floor robot can do.
    # v2 (4:50 PM): these are EXTRA candidates reserved for the floor robot (flag below); the normal
    # candidates are still generated, so if the floor robot can't actually reach one (e.g. the middle
    # of a wide top), the repair loop falls back to the normal view instead of a short crane view.
    n_before = sum(len(c) for c in cams); fl_todo = todo.copy()
    for s in STANDOFFS:
        c = S + N * s
        ok = fl_todo & (N[:, 2] > 0.3) & (c[:, 2] > CAM_ZMIN) & (c[:, 2] <= FLOOR_CAM_Z) & (occ.clearance(c) > CLEAR_CAM) & (hangar_dist(c) > CLEAR_CAM)
        cams.append(c[ok]); dirs.append(-N[ok]); stand.append(np.full(ok.sum(), s)); fl_todo &= ~ok
    n_floor_only = sum(len(c) for c in cams) - n_before
    for s in STANDOFFS:                                               # try the long standoff first
        c = S + N * s
        ok = todo & (c[:, 2] > CAM_ZMIN) & (occ.clearance(c) > CLEAR_CAM) & (hangar_dist(c) > CLEAR_CAM)
        cams.append(c[ok]); dirs.append(-N[ok]); stand.append(np.full(ok.sum(), s)); todo &= ~ok
    # LOW SIDES (Sat 9:00 AM, B34): a side face close to the floor (a 30 cm part, wheels, a box's lower edge)
    # can't be seen straight-on: the camera would sit at its own height, below 0.4 m. Look DOWN onto it
    # at 35-55 deg instead (incidence 35-55 deg, inside the 60 deg limit), from where the floor robot reaches.
    low = (np.abs(N[:, 2]) < 0.5) & (S[:, 2] < 1.0)
    if low.any():
        nh = N[low, :2] / np.maximum(np.linalg.norm(N[low, :2], axis=1, keepdims=True), 1e-6)   # horizontal outward direction
        for t in np.radians([15, 35, 55]):                                # 15 deg (B39): sees INTO a channel under an overhang
            for sd in (1.3, 1.8):
                u = np.c_[np.cos(t) * nh, np.full(len(nh), np.sin(t))]   # from patch: outward and up
                c = S[low] + sd * u
                ok = (c[:, 2] > CAM_ZMIN) & (c[:, 2] <= FLOOR_CAM_Z) & (occ.clearance(c) > CLEAR_CAM) & (hangar_dist(c) > CLEAR_CAM)
                cams.append(c[ok]); dirs.append(-u[ok]); stand.append(np.full(ok.sum(), sd))
    # Undersides too high for the floor robot (e.g. outer wing, 5-7.5 m): OBLIQUE views from below
    # and to the side, so the camera (and the crane cables above it) can sit beyond the wing's edge.
    # Tilt 35-55 deg from vertical keeps the incidence on a flat underside within 60 deg.
    if OBLIQUE:
        # Wider search (Fri 4:05 PM): tilts 30-60 deg, 16 directions, up to 2.6 m away. The camera may
        # sit up to ~3 m in from a wing edge (crane frame + cables stay outside the wing; the arm
        # reaches in), which can cover most of the chord from the front and back edges.
        hi_down = (N[:, 2] < -0.7) & (S[:, 2] - UNDER_CAM_Z > UNDER_MAX * 0.9)
        for t in np.radians([30, 45, 60]):
            for a in np.radians(np.arange(0, 360, 22.5)):
                for sd in (1.6, 2.2, 2.6):
                    u = np.array([np.sin(t) * np.cos(a), np.sin(t) * np.sin(a), -np.cos(t)])   # from patch to camera
                    c = S[hi_down] + sd * u
                    ok = (c[:, 2] > CAM_ZMIN) & (occ.clearance(c) > CLEAR_CAM) & (hangar_dist(c) > CLEAR_CAM)
                    cams.append(c[ok]); dirs.append(np.tile(-u, (ok.sum(), 1))); stand.append(np.full(ok.sum(), sd))
    C, Dd, St = np.vstack(cams), np.vstack(dirs), np.concatenate(stand)
    floor_only = np.zeros(len(C), bool); floor_only[n_before:n_before + n_floor_only] = True
    candidates.floor_only = floor_only                                # read by the planner (kept off the return value
    return C, Dd, St, int(todo.sum())                                 #   so older callers keep working)


def coverage(cams, dirs, P, Nrm):
    """For each candidate, the list of patch indices it sees."""
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
    out = []
    for c, d in zip(cams, dirs):
        up = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0])
        u = np.cross(up, d); u /= np.linalg.norm(u); w = np.cross(d, u)   # camera's sideways and up axes
        _, idx, _ = tree.search_radius_vector_3d(c, D_MAX)            # patches within reach
        idx = np.asarray(idx)
        if not len(idx): out.append(idx); continue
        v = P[idx] - c; depth = v @ d                                 # distance along the optical axis
        inside = (depth > D_MIN) & (depth < D_MAX) \
            & (np.abs(v @ u) < depth * np.tan(HALF_FOV[0])) & (np.abs(v @ w) < depth * np.tan(HALF_FOV[1])) \
            & (-(Nrm[idx] @ d) > np.cos(MAX_INC))                     # patch faces the camera steeply enough
        out.append(idx[inside])
    return out


def greedy_cover(cov, n_patches, need=None, allowed=None, min_gain=1, weight=None):
    """Pick candidates until every coverable patch is seen. Returns (chosen, n_coverable, n_seen).
    need:    which patches still need a view (default: all)
    allowed: which candidates may be used (e.g. not ones that proved unreachable)
    min_gain: a view must cover at least this many still-needed patches to be chosen
    weight:   value per patch for each candidate (e.g. crane views count less: they cost more time)
    'Lazy' greedy: a candidate's gain can only shrink, so we re-check only the top of a priority queue."""
    import heapq
    need = np.ones(n_patches, bool) if need is None else need.copy()
    allowed = np.ones(len(cov), bool) if allowed is None else allowed
    coverable = np.zeros(n_patches, bool)
    for i, c in enumerate(cov):
        if allowed[i]: coverable[c] = True
    todo = need & coverable                                           # patches we can and must still cover
    chosen = []; w = np.ones(len(cov)) if weight is None else weight
    heap = [(-w[i] * np.count_nonzero(todo[c]), i) for i, c in enumerate(cov) if allowed[i] and len(c)]
    heapq.heapify(heap)
    while heap:
        _, i = heapq.heappop(heap)
        g = int(np.count_nonzero(todo[cov[i]]))                       # its gain right now
        if g < min_gain: continue                                     # not worth a trip (e.g. one tiny sliver)
        if heap and w[i] * g < -heap[0][0]:                           # someone else may be better now
            heapq.heappush(heap, (-w[i] * g, i)); continue
        chosen.append(i); todo[cov[i]] = False                        # take it
    return chosen, int((need & coverable).sum()), int((need & coverable & ~todo).sum())
