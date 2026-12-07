"""Find the unknown object by CHANGE DETECTION against the hangar map.

AUTONOMY SIDE: uses only the hangar STL, the lidar points and ESTIMATED poses.

Idea: for every lidar beam we know, from the hangar STL alone, how far it SHOULD
travel in the empty hangar. If the measured range is clearly SHORTER, something
that is not part of the hangar is in the way -> "foreground". Foreground points
are grouped into clusters; every well-supported cluster is an object (branch
multi-object: the submitted version kept only the best one). No assumption about
the objects' shape, size, position, orientation or number.

History (why it works this way):
  v1 kept points > 15 cm from the hangar surface -> silently threw away a 10 cm
     part lying on the floor. v2 compared beam ranges instead (a 10 cm part seen
     from 30 m shortens the beam by ~25 cm, ~8x the noise) -> but thin railings
     produced false "short" beams. v3 (this) adds a per-beam uncertainty
     threshold, ignores short beams that land on known structure, and prefers
     clusters seen by 2+ lidars.
"""
import numpy as np
import open3d as o3d

_RC = {}                                              # cache: hangar raycasting engine, built once
FLOOR_BAND_M = 0.20                                   # below this height a point is judged by range-differencing only
STRUCT_MARGIN_M = 0.10                                # above it, it must also be > 10 cm from any hangar structure
MIN_OBJ_PTS = 10                                      # multi-object: a 2nd, 3rd... object needs this many points (thinned to 5 cm)


def _hangar_rc(hangar_stl):
    """Raycasting engine containing ONLY the hangar (the map)."""
    if hangar_stl not in _RC:
        m = o3d.io.read_triangle_mesh(str(hangar_stl))
        rc = o3d.t.geometry.RaycastingScene()
        rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        _RC[hangar_stl] = rc
    return _RC[hangar_stl]


def foreground(points_local, T_est, hangar_stl, sigma_m=0.03, k=4.0, min_drop_m=0.10,
               pose_sigma_m=0.002, pose_sigma_deg=0.002):
    """Return the world-frame points whose measured range is shorter than the map predicts.

    Threshold is computed PER BEAM: how much could this beam's range differ just from
    lidar noise and from the sensor pose being slightly wrong?
        lidar range noise:   sigma_m
        pose position error: pose_sigma_m / cos(incidence)
        pose angle error:    range x angle x tan(incidence)
    (grazing beams are very sensitive to pose error; steep beams are not).
    A beam counts as foreground only if it is short by more than k x that sigma."""
    r = np.linalg.norm(points_local, axis=1)          # measured range of every point
    keep = r > 0.2                                    # ignore anything closer than 20 cm (sensor housing/mount)
    p, r = points_local[keep], r[keep]
    d_world = (p / r[:, None]) @ T_est[:3, :3].T      # each beam's direction in the world (using the ESTIMATED pose)
    o = np.repeat(T_est[:3, 3][None], len(p), 0)      # each beam's start = estimated sensor position
    rays = np.hstack([o, d_world]).astype(np.float32)
    ans = _hangar_rc(hangar_stl).cast_rays(o3d.core.Tensor(rays))   # cast the same beams into the EMPTY hangar map
    expected = ans["t_hit"].numpy()                   # how far each beam would go if nothing were there
    cosinc = np.clip(np.abs(np.sum(ans["primitive_normals"].numpy() * d_world, 1)), 0.05, 1.0)  # cos(incidence)
    taninc = np.sqrt(1 - cosinc ** 2) / cosinc        # tan(incidence): large for grazing beams
    # Noise measured from THIS scan (B29): most beams hit the empty hangar, so (expected - measured) is
    # mostly pure range noise. Robust spread (MAD) of those differences = this lidar's real noise today.
    # Use the larger of that and the datasheet value, so a noisier-than-spec sensor can't flood detection.
    res = (expected - r)[np.isfinite(expected)]
    res = res[np.abs(res) < 0.5]                      # leave out beams clearly stopped by the object itself
    if len(res) > 1000:
        sigma_m = max(sigma_m, 1.4826 * float(np.median(np.abs(res - np.median(res)))))
    sig = np.sqrt(sigma_m ** 2                        # per-beam uncertainty: noise ...
                  + (pose_sigma_m / cosinc) ** 2      #   ... + position error effect ...
                  + (np.nan_to_num(expected, posinf=0) * np.radians(pose_sigma_deg) * taninc) ** 2)  # ... + angle error effect
    drop = np.maximum(min_drop_m, k * sig)            # how much shorter than expected a beam must be (at least 10 cm)
    fg = np.isfinite(expected) & (r < expected - drop)   # foreground = clearly shorter than the empty hangar predicts
    w = p[fg] @ T_est[:3, :3].T + T_est[:3, 3]        # those points in world coordinates
    # Edge artifacts: a beam grazing a thin edge (railing, deck lip) can come back "short"
    # from a tiny pose error. If the point lies ON known structure (not the floor), it is
    # the hangar, not the object. Points near the floor are kept: a small part lying on
    # the floor is exactly what we are looking for.
    if len(w):
        d_map = _hangar_rc(hangar_stl).compute_distance(o3d.core.Tensor(w.astype(np.float32))).numpy()   # distance to nearest hangar surface
        w = w[(w[:, 2] < FLOOR_BAND_M) | (d_map > STRUCT_MARGIN_M)]   # keep: near the floor, OR clearly away from structure
    return w


def detect_object(scans, hangar_stl, eps_m=0.6, min_points=5, **kw):
    """Combine all lidars' foreground points and pick out the object.
    scans: list of (points_local, T_est) or (points_local, T_est, pose_sigma_m, pose_sigma_deg).
    Returns {points, bmin, bmax (bounding box), n_obj, n_sensors, ...} or None if nothing found."""
    fgs, src = [], []
    for k, sc in enumerate(scans):                    # for each lidar's scan:
        if not len(sc[0]): continue                   #   skip empty scans
        extra = dict(pose_sigma_m=sc[2], pose_sigma_deg=sc[3]) if len(sc) == 4 else {}   # that lidar's pose uncertainty
        w = foreground(sc[0], sc[1], hangar_stl, **{**kw, **extra})                     #   its foreground points
        fgs.append(w); src.append(np.full(len(w), k)) #   remember which lidar each point came from
    fg = np.vstack(fgs) if fgs else np.zeros((0, 3))  # all foreground points together
    src = np.concatenate(src) if src else np.zeros(0, int)
    if len(fg) < min_points:                          # nothing (or almost nothing) in the hangar
        return None
    # B35 (Sat 9:45 AM): thin to one point per 5 cm cube per lidar before clustering. A lidar 2-3 m from the
    # object (787 nose moved next to the east wall) puts ~1 M points in a few square metres; DBSCAN keeps every
    # point's neighbour list in memory and the run was killed (out of memory) with no message. Thinning keeps
    # the box to within 5 cm and the per-lidar counts that rank clusters.
    n_raw = len(fg)
    _, keep = np.unique(np.c_[np.floor(fg / 0.05).astype(np.int64), src], axis=0, return_index=True)
    fg, src = fg[keep], src[keep]
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(fg))
    lab = np.array(pc.cluster_dbscan(eps=eps_m, min_points=min_points))   # DBSCAN: points within 0.6 m chain into one cluster
    if lab.max() < 0:                                 # no cluster formed (only scattered noise)
        return None
    # A real object is seen from more than one lidar; edge artifacts usually come from one.
    # Rank clusters by (number of lidars that see it, capped at 3; then number of points).
    ranks = []
    for c in range(lab.max() + 1):
        m = lab == c
        ranks.append((min(len(np.unique(src[m])), 3), m.sum(), c))
    best = max(ranks)[2]
    # MULTI-OBJECT (branch multi-object, after submission): keep EVERY real object, not just the best one.
    # A cluster counts as an object if 2+ lidars see it and it has >= MIN_OBJ_PTS points (the layout
    # guarantees 2 good views of a 30 cm part, >= 12 points); the best cluster always counts. Single-lidar
    # clusters stay ignored (edge artifacts). All objects are scanned, and all are blocked in the safety map.
    keepc = [c for (nl, npts, c) in ranks if (nl >= 2 and npts >= MIN_OBJ_PTS) or c == best]
    objects = []
    for c in sorted(keepc, key=lambda c: -int((lab == c).sum())):
        q = fg[lab == c]
        objects.append(dict(bmin=q.min(0), bmax=q.max(0), n_pts=len(q), n_sensors=int(len(np.unique(src[lab == c])))))
    m = np.isin(lab, keepc); obj = fg[m]               # all objects' points together
    return dict(points=obj, bmin=obj.min(0), bmax=obj.max(0),       # one box around ALL objects (the planning area)
                objects=objects,                                    # each object's own box
                n_fg=n_raw, n_clusters=int(lab.max() + 1), n_obj=len(obj),
                n_sensors=int(len(np.unique(src[m]))))              # how many lidars contributed
