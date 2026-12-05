"""Step 6 check.
A) Visibility map: which parts of the hangar can the fixed lidars (config/lidar_layout.json) see?
B) Lidar self-localization: survey pose (with error) -> ICP to hangar map.
C) Object detection on the 787 + 5 test objects at random poses.
Test-only: compares against ground truth to grade the result."""
import sys, time
from pathlib import Path
import numpy as np
import open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar
from sim.layout import fixed_lidar_poses
from sim.poses import perturb, rot_zyx
from autonomy.localize import refine_pose_icp
from autonomy.detect import detect_object

HANGAR = ROOT / "data/Hangar_model.stl"
OUT = ROOT / "out/step6"; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s); lines.append(s)
rng = np.random.default_rng(42)                   # seeded = repeatable results
lid = Lidar(rng=rng)
TRUE = fixed_lidar_poses()                        # TRUE lidar poses (simulator only)
log(f"{len(TRUE)} fixed lidars (config/lidar_layout.json)")

# ---------- A) visibility map ----------
empty = Scene(HANGAR)
xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)
for zlev in (0.3, 3.0, 8.0):
    G = np.array([[x, y, zlev] for y in ys for x in xs])
    cnt = np.zeros(len(G), int)                   # how many lidars see each grid point
    for T in TRUE:
        v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
        loc = u @ T[:3, :3]                      # direction in sensor frame
        el = np.degrees(np.arcsin(np.clip(loc[:, 2], -1, 1)))
        infov = (el >= -7) & (el <= 52) & (dist <= 40) & (dist >= 0.1)   # inside the FOV band and range
        t, _, _ = empty.cast(np.repeat(T[:3, 3][None], len(G), 0), u)
        clear = t >= dist - 0.05                  # nothing blocks the line of sight
        cnt += infov & clear
    log(f"\nheight z={zlev} m: seen by >=1 lidar {np.mean(cnt>=1)*100:.0f}%, by >=2 {np.mean(cnt>=2)*100:.0f}%")
    log("   map (top = north wall, digit = how many lidars see it, '.' = none):")
    M = cnt.reshape(len(ys), len(xs))[::-1]
    for row in M[::2]:
        log("   " + "".join("." if c == 0 else (str(c) if c < 10 else "+") for c in row[::1]))

# ---------- B) self-localization ----------
log("\nB) lidar pose: survey estimate vs after ICP to hangar map (error vs truth)")
scans_empty = [lid.capture(empty, T, dwell_s=2.0)[0] for T in TRUE]   # each lidar scans the EMPTY hangar
EST = []
for i, (T, p) in enumerate(zip(TRUE, scans_empty)):
    T0 = perturb(T, 0.010, 0.10, rng)            # survey: ~10 mm, 0.1 deg
    T1, fit, rmse = refine_pose_icp(p, T0, str(HANGAR))   # AUTONOMY: match the scan to the hangar map
    e0 = np.linalg.norm(T0[:3, 3] - T[:3, 3]) * 1000   # error before ICP (mm) - test only
    e1 = np.linalg.norm(T1[:3, 3] - T[:3, 3]) * 1000   # error after ICP (mm) - test only
    a1 = np.degrees(np.arccos(np.clip((np.trace(T1[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
    log(f"   lidar {i}: survey err {e0:5.1f} mm -> ICP {e1:5.1f} mm, {a1:.3f} deg (fitness {fit:.2f})")
    EST.append(T1)                                # the ESTIMATED pose is what autonomy uses from now on

# ---------- C) detection ----------
def place(mesh, rng, xy=None, tilt=True):
    R = rot_zyx(rng.uniform(0, 360), rng.uniform(-30, 30) if tilt else 0, rng.uniform(-30, 30) if tilt else 0)
    m = o3d.geometry.TriangleMesh(mesh); m.rotate(R, center=(0, 0, 0))
    b = m.get_axis_aligned_bounding_box()
    if xy is None: xy = rng.uniform([-30, -25], [30, 25])
    m.translate([xy[0] - b.get_center()[0], xy[1] - b.get_center()[1], -b.min_bound[2]])
    return m

cases = [("b787_10 (as given)", ROOT / "data/b787_10.stl", None, None)]
for f in sorted((ROOT / "data/test_objects").glob("*.stl")):
    cases.append((f.stem, f, None, True))
cases.append(("vehicle_block near wall, under gallery", ROOT / "data/test_objects/vehicle_block.stl", (36.0, -33.0), False))

log("\nC) detection (background subtraction + clustering)")
for name, path, xy, tilt in cases:
    mesh = o3d.io.read_triangle_mesh(str(path))
    if tilt is not None:
        mesh = place(mesh, rng, xy, tilt)
    tmp = OUT / "_placed.stl"; mesh.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(tmp), mesh)
    sc = Scene(HANGAR, tmp)
    t0 = time.time()
    scans = [(lid.capture(sc, T, dwell_s=5.0)[0], Te) for T, Te in zip(TRUE, EST)]   # sim from TRUE pose, autonomy gets ESTIMATED pose
    det = detect_object(scans, str(HANGAR))       # AUTONOMY: find the object using only the hangar map
    dt = time.time() - t0
    tb = mesh.get_axis_aligned_bounding_box()
    tmin, tmax = np.asarray(tb.min_bound), np.asarray(tb.max_bound)
    if det is None:
        log(f"   {name:40s} NOT FOUND  (true size {np.round(tmax-tmin,2)})"); continue
    cerr = np.linalg.norm((det['bmin'] + det['bmax']) / 2 - (tmin + tmax) / 2)
    log(f"   {name:40s} found: {det['n_obj']:,} pts, {det['n_clusters']} clusters | "
        f"true size {np.round(tmax-tmin,2)} seen size {np.round(det['bmax']-det['bmin'],2)} | "
        f"centre err {cerr:.2f} m | {dt:.1f} s")
(OUT / "report.txt").write_text("\n".join(lines))
print("\nsaved", OUT / "report.txt")
