"""SANITY CHECK: put ANY STL anywhere in the hangar and watch the system handle it.

Examples:
  python3 scripts/try_object.py --stl data/test_objects/engine_like.stl --x 10 --y -5 --yaw 30
  python3 scripts/try_object.py --stl ~/Downloads/my_part.stl --x -20 --y 15 --yaw 90 --roll 20
  python3 scripts/try_object.py --stl data/b787_10.stl                     (as given: no move)

What happens:
  1. The STL is placed: rotated (yaw/pitch/roll, degrees), its centre moved to (x, y), and set
     down so it rests on the floor (or lifted to --z). Units: metres; files in millimetres are
     detected (bigger than 200 m) and scaled. The placement is checked: inside the hangar, not
     cutting through walls/galleries/stairs, not taller than the crane bridge allows.
  2. The full planning pipeline runs on SIMULATED SENSOR DATA ONLY (the planner never opens
     your STL - Rule 7): detect -> map -> crane lidar -> surface -> views -> robot assignment.
  3. TEST ONLY: the result is graded against your STL (how much of its real surface the plan covers).
  4. A 3D page opens in your browser: your object (grey, see-through), what the planner saw and
     planned (coloured), camera and robot positions. Tick the boxes to show/hide layers.
Outputs in out/try/<name>/: report.txt, view.html, placed.stl"""
import sys, argparse, time, webbrowser
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
from sim.scene import Scene
from sim.poses import rot_zyx
from autonomy.reach import HangarMap
from plan_pipeline import plan
from eval.plan_viewer import write as write_viewer

ap = argparse.ArgumentParser(description="Sanity check: any STL, anywhere in the hangar")
ap.add_argument("--stl", required=True, help="path to your STL")
ap.add_argument("--x", type=float, default=None, help="centre x in the hangar (m), -40..40. Omit both x and y to keep the file's own position")
ap.add_argument("--y", type=float, default=None, help="centre y in the hangar (m), -36..36")
ap.add_argument("--z", type=float, default=0.0, help="height of the object's lowest point (m); 0 = resting on the floor")
ap.add_argument("--yaw", type=float, default=0.0, help="turn about the vertical axis (deg)")
ap.add_argument("--pitch", type=float, default=0.0, help="tilt nose up/down (deg)")
ap.add_argument("--roll", type=float, default=0.0, help="tilt sideways (deg)")
ap.add_argument("--scale", type=float, default=None, help="multiply the STL by this (e.g. 0.001 for mm). Default: automatic")
ap.add_argument("--name", default=None, help="name for the output folder (default: STL file name)")
ap.add_argument("--max-views", type=int, default=800, help="robot-assign at most this many views (random sample) to keep it fast; 0 = all")
ap.add_argument("--seed", type=int, default=1, help="random seed (same seed = same result)")
ap.add_argument("--force", action="store_true", help="run even if the placement check fails")
ap.add_argument("--no-open", action="store_true", help="don't open the browser at the end")
ap.add_argument("--random", action="store_true", help="random position and heading inside the hangar (uses --seed)")
ap.add_argument("--scan-args", default="", help='extra options for the full scan, e.g. "--seed 3 --noise-x 2"')
ap.add_argument("--full", action="store_true", help="after planning, run the FULL simulated scan (robots, captures, re-planning) and grade it")
A = ap.parse_args()

HANGAR = ROOT / "data/Hangar_model.stl"
src = Path(A.stl).expanduser()
name = A.name or src.stem
OUT = ROOT / "out/try" / name; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s, flush=True); lines.append(s)
T0 = time.time()

# ---------- 1. place the object (SIMULATOR side: this is the only place the STL is opened) ----------
mesh = o3d.io.read_triangle_mesh(str(src))
if len(mesh.triangles) == 0: sys.exit(f"Could not read any triangles from {src}")
ext = np.asarray(mesh.get_axis_aligned_bounding_box().get_extent())
scale = A.scale if A.scale is not None else (0.001 if ext.max() > 200 else 1.0)
if scale != 1.0: mesh.scale(scale, center=(0, 0, 0))
if scale == 0.001 and A.scale is None: log(f"note: file looks like millimetres (largest size {ext.max():.0f}) -> scaled by 0.001")
if A.random: A.yaw = float(np.random.default_rng(A.seed + 1000).uniform(0, 360))
mesh.rotate(rot_zyx(A.yaw, A.pitch, A.roll), center=mesh.get_axis_aligned_bounding_box().get_center())
b = mesh.get_axis_aligned_bounding_box(); c = b.get_center()
if A.random:                                                            # random spot where the object fits (2 m from walls/stairs)
    r = np.random.default_rng(A.seed); half = np.asarray(b.get_extent())[:2] / 2
    for _ in range(200):
        A.x, A.y = r.uniform(-37.5 + half[0], 37.5 - half[0]), r.uniform(-33.5 + half[1], 33.5 - half[1])
        if not (A.x + half[0] > 33.5 and A.y + half[1] > 23.0): break   # keep clear of the stair tower
    log(f"random placement (seed {A.seed}): centre at x {A.x:.1f}, y {A.y:.1f}, yaw {A.yaw:.0f} deg")
tx = 0.0 if A.x is None else A.x - c[0]; ty = 0.0 if A.y is None else A.y - c[1]
mesh.translate([tx, ty, A.z - b.min_bound[2]])
mesh.compute_triangle_normals()
b = mesh.get_axis_aligned_bounding_box(); lo, hi = np.asarray(b.min_bound), np.asarray(b.max_bound)
log(f"OBJECT {src.name}: {len(mesh.triangles):,} triangles | size {np.round(hi - lo, 2)} m | "
    f"box x {lo[0]:.1f}..{hi[0]:.1f}  y {lo[1]:.1f}..{hi[1]:.1f}  z {lo[2]:.1f}..{hi[2]:.1f}")

problems = []
if lo[0] < -39.5 or hi[0] > 39.5 or lo[1] < -35.5 or hi[1] > 35.5: problems.append("sticks out of the hangar (interior is x -40..40, y -36..36)")
if hi[2] > 19.2: problems.append(f"top at {hi[2]:.1f} m is above 19.2 m: the crane bridge can't pass over it (Decision D16)")
samp = np.asarray(mesh.sample_points_uniformly(20000).points)
d = HangarMap(HANGAR)(samp)                                             # distance to walls/galleries/stairs (floor excluded)
if (d < 0.05).any(): problems.append(f"cuts through hangar structure (walls/galleries/stairs) at {int((d < 0.05).sum())} sample points")
for p in problems: log(f"PLACEMENT PROBLEM: {p}")
if problems and not A.force: sys.exit("Fix the placement (or add --force to run anyway).")
if not problems: log("placement OK: inside the hangar, clear of structure, under the crane limit")
o3d.io.write_triangle_mesh(str(OUT / "placed.stl"), mesh)

# ---------- 2. run the system on simulated sensor data ----------
scene = Scene(HANGAR, OUT / "placed.stl")
rng = np.random.default_rng(A.seed)
res = plan(scene, HANGAR, rng, sample=A.max_views, log=log)
if res is None: (OUT / "report.txt").write_text("\n".join(lines)); sys.exit(1)

# ---------- 3. TEST ONLY: grade against the true surface ----------
TP = np.asarray(scene.object.sample_points_uniformly(100_000).points)
tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(res["P"])))
nn = np.array([tree.search_knn_vector_3d(p, 1)[1][0] for p in TP])
dist = np.linalg.norm(TP - res["P"][nn], axis=1)
seen = dist < 0.4                                                       # true surface the lidars saw (a patch is nearby)
pr = res["patch_robot"][nn]
tl, th = lo, hi; dl, dh = res["bmin"], res["bmax"]
log("\nTEST (compares with your STL - the planner never saw it):")
log(f"  detected box vs true box: size {np.round(dh - dl, 2)} vs {np.round(th - tl, 2)} m | centre off by {np.linalg.norm((dl + dh) / 2 - (tl + th) / 2):.2f} m | top {dh[2]:.2f} vs {th[2]:.2f} m")
log(f"  true surface seen by the lidars: {seen.mean()*100:.1f}%")
samp_note = " (estimated from a sample of views)" if res["sampled"] else ""
log(f"  true surface with a planned, reachable view{samp_note}: floor robot {np.mean(seen & (pr=='floor'))*100:.1f}% + "
    f"crane head {np.mean(seen & (pr=='crane'))*100:.1f}% = {np.mean(seen & np.isin(pr, ['floor','crane']))*100:.1f}%")
log(f"  view planned but unreachable: {np.mean(seen & (pr=='none'))*100:.1f}% | no view yet: {np.mean(~seen | (pr==''))*100:.1f}%")
log("  (Steps 9b/10 will add: the camera captures themselves, re-planning for gaps, and the real 3 mm coverage score.)")
log(f"\ntotal {time.time() - T0:.0f} s | outputs in {OUT}")

title = f"{name}: placed at x {np.mean([lo[0],hi[0]]):.1f}, y {np.mean([lo[1],hi[1]]):.1f}, yaw {A.yaw:.0f}°"
write_viewer(OUT / "view.html", title, scene.object, res, lines)
(OUT / "report.txt").write_text("\n".join(lines))
print("3D view:", OUT / "view.html")
if not A.no_open: webbrowser.open((OUT / "view.html").resolve().as_uri())
if A.full:                                                              # the real test: scan it with the robots
    import subprocess
    print("\n==== FULL SIMULATED SCAN (robots, tracker carts, captures, re-planning) ====", flush=True)
    import shlex
    rc = subprocess.run([sys.executable, str(ROOT / "scripts/step9b_test.py"), "--stl", str(OUT / "placed.stl"), "--out", str(OUT)]
                   + shlex.split(A.scan_args))                          # e.g. seeds / sensitivity knobs from run_matrix.py
    if rc.returncode != 0: print(f"FULL SCAN FAILED: exit code {rc.returncode} (negative = killed by a signal: -9 out of memory, -11 crash)", flush=True)
