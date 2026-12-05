"""Coarse surface model of the object from sensor points (AUTONOMY: sensor data only).

The fixed lidars give a rough (~3 cm noise) picture of the object. We turn it into
SURFACE PATCHES: small pieces of surface (one per 0.3 m cell) with a position and an
outward normal. The planner then places a camera in front of each patch.

Outward normal: a lidar can only see the side of a surface that faces it, so each
normal is flipped to point toward the sensor that measured it."""
import numpy as np
import open3d as o3d


def surface_patches(points, origins, cell=0.30, k=20):
    """points: (N,3) object points (world); origins: (N,3) position of the sensor that saw each point.
    Returns (P, Nrm): patch centres and unit outward normals."""
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(k))        # plane fit through the k nearest points
    n = np.asarray(pc.normals)
    flip = np.sum(n * (origins - points), 1) < 0                      # normal points away from the sensor?
    n[flip] *= -1                                                     #   -> flip it toward the sensor (outward)
    pc.normals = o3d.utility.Vector3dVector(n)
    ds = pc.voxel_down_sample(cell)                                   # one averaged point + normal per 0.3 m cell
    P, Nrm = np.asarray(ds.points), np.asarray(ds.normals)
    L = np.linalg.norm(Nrm, axis=1); keep = L > 0.3                   # averaged normals that cancel = unreliable (thin edges)
    return P[keep], Nrm[keep] / L[keep, None]


def add_patches(P, Nrm, newP, newN, cell=0.30):
    """Merge newly seen patches (e.g. from Zivid captures) into the model, skipping duplicates."""
    if len(P) == 0: return newP, newN
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
    new = [i for i, p in enumerate(newP) if tree.search_radius_vector_3d(p, cell * 0.7)[0] == 0]
    return np.vstack([P, newP[new]]), np.vstack([Nrm, newN[new]])


def drop_isolated(P, N, radius=1.0, min_neighbours=4):
    """Remove lone patches (lidar noise: a few stray points far from everything else).
    A real surface piece has neighbours within 1 m; a noise blip on the floor does not."""
    tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
    keep = np.array([tree.search_radius_vector_3d(p, radius)[0] > min_neighbours for p in P])
    # B28: a whole object smaller than ~1 m (e.g. a 30 cm part) has only a handful of patches, all
    # "isolated" by this test. If the filter would remove most of the surface, it is the object, not noise.
    if len(P) < 30 or keep.mean() < 0.5:
        keep[:] = True
    return P[keep], N[keep], int((~keep).sum())


def box_face_patches(bmin, bmax, step=0.10):
    """B32 · Small objects: hypothesis patches on the 4 sides and top of the DETECTED box.
    A 30 cm part gives the lidars only ~60 points -> 4 coarse patches, mostly on top, so its sides would
    never get a view. These guesses send the camera to every side; a guess that turns out wrong (camera looked,
    nothing there) is dropped like any other hypothesis. Returns (P, N)."""
    lo, hi = np.asarray(bmin, float), np.asarray(bmax, float); P, N = [], []
    def grid(a0, a1): n = max(2, int(np.ceil((a1 - a0) / step))); return a0 + (np.arange(n) + 0.5) * (a1 - a0) / n
    zs = grid(lo[2] + 0.02, hi[2])                                    # skip the strip touching the floor
    for ax, sgn, val in ((0, -1, lo[0]), (0, 1, hi[0]), (1, -1, lo[1]), (1, 1, hi[1])):   # x-, x+, y-, y+ sides
        other = 1 - ax; u = grid(lo[other], hi[other]); U, Z = np.meshgrid(u, zs, indexing="ij")
        p = np.zeros((U.size, 3)); p[:, ax] = val; p[:, other] = U.ravel(); p[:, 2] = Z.ravel()
        n = np.zeros_like(p); n[:, ax] = sgn; P.append(p); N.append(n)
    X, Y = np.meshgrid(grid(lo[0], hi[0]), grid(lo[1], hi[1]), indexing="ij")   # top
    P.append(np.c_[X.ravel(), Y.ravel(), np.full(X.size, hi[2])]); N.append(np.tile([0, 0, 1.0], (X.size, 1)))
    return np.vstack(P), np.vstack(N)


def infer_undersides(occ, P, N, max_gap=7.0, min_z=0.5, cell=0.30):
    """Hypothesise DOWN-facing surfaces the lidars could not see (e.g. wing and belly undersides).
    Wall lidars look DOWN, so they never see a surface that faces down. But they do prove the
    space BELOW it is empty. So: wherever free space (below) meets not-free space (above), and
    measured object surface lies within max_gap above, there is probably an underside right there.
    These patches are hypotheses (+-25 cm); the Zivid measures the real surface when it looks."""
    from autonomy.occupancy import FREE, OCC
    S = occ.state; free = S == FREE; v = occ.v
    bnd = free[:, :, :-2] & ~free[:, :, 1:-1] & ~free[:, :, 2:]       # free voxel with >= 2 not-free voxels on top
    cs = np.concatenate([np.zeros(S.shape[:2] + (1,), int), np.cumsum(S == OCC, axis=2)], axis=2)
    n = int(max_gap / v); K = np.arange(S.shape[2] - 2)
    top = np.minimum(K + 1 + n, S.shape[2])
    occ_above = cs[:, :, top] - cs[:, :, K + 1]                       # object voxels within max_gap above each voxel
    i, j, k = np.nonzero(bnd & (occ_above > 0))
    pts = occ.lo + (np.stack([i, j, k], 1) + [0.5, 0.5, 1.0]) * v      # the face between the free and the not-free voxel
    pts = pts[pts[:, 2] > min_z]
    if not len(pts): return np.zeros((0, 3)), np.zeros((0, 3))
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)).voxel_down_sample(cell)
    U = np.asarray(pc.points)
    if len(P):                                                        # skip where a real (measured) patch already is
        tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
        U = U[[tree.search_radius_vector_3d(u, 0.45)[0] == 0 for u in U]]
    return U, np.tile([0.0, 0.0, -1.0], (len(U), 1))


def infer_hidden(occ, P, N=None, max_gap=7.0, min_z=0.3, cell=0.30):
    """Generalised version of infer_undersides(): hypothesise ANY surface the lidars could not see
    because it faces downward (undersides, the lower curve of the fuselage, engine bottoms...).
    A hidden surface sits where proven-FREE space meets not-free space. Its outward direction is the
    direction in which space becomes free (gradient of a smoothed 'free' map), so a curved lower
    fuselage gets sideways-down normals, not just straight-down ones. Only boundaries that face
    DOWNWARD (lidars look down, so they could not have seen them) and lie within max_gap of measured
    object surface are kept. Hypotheses only: the Zivid confirms or rejects each one."""
    from scipy.ndimage import gaussian_filter, binary_dilation
    from autonomy.occupancy import FREE, OCC
    S = occ.state; free = S == FREE; v = occ.v
    edge = ~free & binary_dilation(free)                              # not-free voxels touching free space
    near_obj = binary_dilation(S == OCC, iterations=int(max_gap / v)) # within max_gap of measured surface
    g = np.gradient(gaussian_filter(free.astype(np.float32), 1.0))    # points from not-free toward free
    i, j, k = np.nonzero(edge & near_obj)
    n = np.stack([g[0][i, j, k], g[1][i, j, k], g[2][i, j, k]], 1)
    L = np.linalg.norm(n, axis=1); ok = L > 1e-3
    n = n[ok] / L[ok, None]; pts = occ.lo + (np.stack([i, j, k], 1)[ok] + 0.5) * v
    keep = (n[:, 2] < -0.25) & (pts[:, 2] > min_z)                    # facing downward, above the floor
    pts, n = pts[keep], n[keep]
    if not len(pts): return np.zeros((0, 3)), np.zeros((0, 3))
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts)); pc.normals = o3d.utility.Vector3dVector(n)
    ds = pc.voxel_down_sample(cell); U, UN = np.asarray(ds.points), np.asarray(ds.normals)
    UN = UN / np.maximum(np.linalg.norm(UN, axis=1, keepdims=True), 1e-9)
    if len(P):                                                        # skip where a measured patch FACING THE SAME WAY already is
        # (Fri 4:15 PM fix: a thin wing's TOP skin is only 0.2-0.5 m above its underside; a distance-only
        #  test treated the top patch as "already known" and the underside was never planned.)
        tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
        keep = []
        for u, un in zip(U, UN):
            k, idx, _ = tree.search_radius_vector_3d(u, 0.45)
            keep.append(k == 0 or (N is not None and not np.any(N[np.asarray(idx)] @ un > 0.3)))
        m = np.array(keep, bool); U, UN = U[m], UN[m]
    return U, UN
