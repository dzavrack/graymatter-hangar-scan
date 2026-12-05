"""Run the FULL Tier 1 test suite on one or more lidar layouts, under identical conditions.

Usage:
  python3 scripts/eval_layouts.py                               # tests config/lidar_layout.json
  python3 scripts/eval_layouts.py a.json b.json ...             # tests each file at 5 s and 10 s scan time

Checks ("thorough"):
  visibility   seen by >=1 lidar: floor / 3 m / 8 m >= 99.5%, 15 m >= 95%, around the 787 >= 95%
               seen by >=2 lidars: floor >= 95%, around the 787 >= 95%
  detection    a 30 x 20 x 10 cm part at 8 random spots AND directly under every lidar
               (its blind spot) must be found with >= 10 points each;
               5 test objects at random poses + the 787 must be found, with the detected
               TOP within 0.5 m of the true top (crane safety).
Every layout sees the SAME random spots/poses (random generators re-seeded per layout),
so results are directly comparable. Ground truth is used ONLY to grade (test code)."""
import sys, json
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene                                      # simulator: builds the scene, casts rays
from sim.sensors import Lidar                                    # simulator: Mid-360 model
from sim.poses import pose, rot_zyx, perturb
from autonomy.detect import detect_object                        # AUTONOMY: the code being tested
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)
face = lambda x, y: float(np.degrees(np.arctan2(-y, -x)))        # aim each lidar at the hangar centre

# ---- which layouts to test ----
files = [a for a in sys.argv[1:] if a.endswith(".json")] or [str(ROOT / "config/lidar_layout.json")]
LAYOUTS = {}
for fpath in files:
    ms = [tuple(L["xyz"]) for L in json.load(open(fpath))["lidars"]]   # mount positions from the file
    LAYOUTS[f"{Path(fpath).stem} (5 s)"] = (ms, 5.0)                     # standard 5 s search scan
    LAYOUTS[f"{Path(fpath).stem} (10 s)"] = (ms, 10.0)                   # longer scan = more points per lidar

# ---- visibility test points ----
empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")
xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)        # 2 m grid over the floor
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
Gp = grid(0.3); Gp = Gp[rc.compute_distance(o3d.core.Tensor(Gp.astype(np.float32))).numpy() > 0.5]   # floor not inside the 787
GRIDS = [("floor", empty, grid(0.3), 0.995, 0.95), ("3m", empty, grid(3.0), 0.995, 0), ("8m", empty, grid(8.0), 0.995, 0),
         ("15m", empty, grid(15.0), 0.95, 0), ("787", plane, Gp, 0.95, 0.95)]   # (name, scene, points, need>=1, need>=2)

def vis_one(scene, T, G):
    """Which points in G can the lidar at pose T see? (FOV, 40 m range, line of sight)"""
    v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
    el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))     # elevation in the sensor frame
    t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)         # first hit along the line of sight
    return (el >= -7) & (el <= 52) & (dist <= 40) & (t >= dist - 0.05)

small = o3d.io.read_triangle_mesh(str(ROOT / "data/test_objects/small_part_30cm.stl"))
objs = sorted((ROOT / "data/test_objects").glob("*.stl")) + [ROOT / "data/b787_10.stl"]
summary = []
for name, (mounts, dwell) in LAYOUTS.items():
    P = [pose(list(m), yaw_deg=face(m[0], m[1]), roll_deg=180) for m in mounts]   # upside-down lidar poses
    log(f"\n== {name}  ({len(P)} lidars, {dwell:.0f} s scan)")

    # -- 1) visibility --
    vis_ok, vtxt = True, []
    for nm, sc, G, t1, t2 in GRIDS:
        c = np.sum([vis_one(sc, T, G) for T in P], 0)             # how many lidars see each point
        f1, f2 = np.mean(c >= 1), np.mean(c >= 2); ok = f1 >= t1 and f2 >= t2; vis_ok &= ok
        vtxt.append(f"{nm} {f1*100:.1f}/{f2*100:.0f}%{'' if ok else ' FAIL'}")
    log("   visibility (>=1 / >=2): " + " | ".join(vtxt))

    # -- 2) detection --
    lid = Lidar(rng=np.random.default_rng(1)); rng = np.random.default_rng(7)   # same seeds for every layout
    def place(mesh, xy, tilt):
        """Put a copy of 'mesh' at floor position xy, random heading (and tilt), resting on the floor."""
        m = o3d.geometry.TriangleMesh(mesh)
        m.rotate(rot_zyx(rng.uniform(0, 360), rng.uniform(-30, 30) * tilt, rng.uniform(-30, 30) * tilt), center=(0, 0, 0))
        b = m.get_axis_aligned_bounding_box(); m.translate([xy[0] - b.get_center()[0], xy[1] - b.get_center()[1], -b.min_bound[2]])
        f = OUT / "_t.stl"; m.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(f), m); return f, m
    def run(f):
        """Simulate every lidar scanning the scene, then run the AUTONOMY detector on the result."""
        sc = Scene(HANGAR, f)
        return detect_object([(lid.capture(sc, T, dwell_s=dwell)[0],          # simulated points (sensor frame)
                               perturb(T, 0.0015, 0.002, rng),                # ESTIMATED pose (~1.5 mm, as measured by ICP)
                               0.002, 0.002) for T in P], str(HANGAR))        # pose uncertainty given to the detector
    spots = list(rng.uniform([-36, -32], [36, 32], (8, 2))) + [np.array(m[:2]) * 0.97 for m in mounts]   # random + under every lidar
    pts = []
    for xy in spots:
        f, m = place(small, xy, 0); det = run(f)
        good = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - xy) < 1.0   # found in the right place?
        pts.append(det['n_obj'] if good else 0)
    sp_ok = min(pts) >= 10                                        # every spot needs >= 10 points on the part
    log(f"   30 cm part: {sum(p >= 10 for p in pts)}/{len(pts)} with >=10 pts (min {min(pts)}); points {pts}")
    ob_ok, otxt = True, []
    for f in objs:
        mesh = o3d.io.read_triangle_mesh(str(f))
        ff, m = (f, mesh) if f.stem == "b787_10" else place(mesh, rng.uniform([-30, -25], [30, 25]), 1)
        det = run(ff); tb = m.get_axis_aligned_bounding_box(); top = tb.max_bound[2]
        good = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - tb.get_center()[:2]) < 1.0 \
               and abs(det['bmax'][2] - top) < 0.5               # right place AND the top seen (crane safety)
        ob_ok &= good; otxt.append(f"{f.stem.split('_')[0]} {'ok' if good else 'FAIL'}" + (f" (top {det['bmax'][2]:.1f}/{top:.1f})" if f.stem == "b787_10" and det else ""))
    log("   objects: " + ", ".join(otxt))
    res = vis_ok and sp_ok and ob_ok
    log(f"   RESULT: {'PASS' if res else 'FAIL'}")
    summary.append((name, len(P), dwell, res, min(pts)))

log("\n==== SUMMARY ====")
for name, n, dwell, res, mn in summary:
    log(f"{'PASS' if res else 'fail'}  {n:2d} lidars  {dwell:4.0f} s  min small-part pts {mn:3d}  {name}")
(OUT / "eval_layouts.txt").write_text("\n".join(lines)); print("saved", OUT / "eval_layouts.txt")
