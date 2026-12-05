"""Symmetric lidar layouts (David, 9:37: "consistent, not sloppy").

Lidars come in MIRRORED sets: a PAIR on a centreline (x=0 or y=0, one per wall)
or a QUAD at (+-x, +-y). Mount levels: 6 m gallery, 12 m gallery, crane runway.
Every combination of up to 3 sets (and up to 4 pairs) is scored on:
  floor 0.3 m, 3 m, 8 m, 15 m heights (>=1 and >=2 views), floor around the 787.
Requirements ("thorough"):
  >=1 view: 99.5% at 0.3/3/8 m, 95% at 15 m (tops of tall objects), 95% around 787
  >=2 views: 95% of floor (0.3 m) and around the 787
Then: fewest lidars; ties -> most even (highest 2-view coverage).
Then the winner gets the detection test (random spots + under every lidar + 787 height)."""
import sys, json, itertools, time
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar
from sim.poses import pose, rot_zyx, perturb
from autonomy.detect import detect_object
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)
face = lambda x, y: float(np.degrees(np.arctan2(-y, -x)))

# ---- symmetric candidate sets ----
SETS = []
for lvl, z in (("6m", 6.6), ("12m", 12.6)):
    SETS.append((f"{lvl} long-wall pair x=0", [(0, -30.2, z), (0, 30.2, z)]))
    for x in (5, 10, 15, 20, 25, 30, 35):
        SETS.append((f"{lvl} long-wall quad x=+-{x}", [(sx * x, sy * 30.2, z) for sx in (-1, 1) for sy in (-1, 1)]))
    SETS.append((f"{lvl} end-wall pair y=0", [(-35.2, 0, z), (35.2, 0, z)]))
    for y in (5, 10, 15, 20, 25):
        SETS.append((f"{lvl} end-wall quad y=+-{y}", [(sx * 35.2, sy * y, z) for sx in (-1, 1) for sy in (-1, 1)]))
for x in (5, 15, 25, 35):
    SETS.append((f"runway quad x=+-{x}", [(sx * x, sy * 34.0, 19.0) for sx in (-1, 1) for sy in (-1, 1)]))
MOUNTS = sorted({m for _, ms in SETS for m in ms})
MID = {m: i for i, m in enumerate(MOUNTS)}
POSE = [pose(list(m), yaw_deg=face(m[0], m[1]), roll_deg=180) for m in MOUNTS]
log(f"{len(SETS)} symmetric sets over {len(MOUNTS)} mount points")

empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")
xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
Gp = grid(0.3); Gp = Gp[rc.compute_distance(o3d.core.Tensor(Gp.astype(np.float32))).numpy() > 0.5]
GRIDS = [("floor 0.3m", empty, grid(0.3), 0.995, 0.95), ("3 m", empty, grid(3.0), 0.995, 0.0),
         ("8 m", empty, grid(8.0), 0.995, 0.0), ("15 m", empty, grid(15.0), 0.95, 0.0),
         ("around 787", plane, Gp, 0.95, 0.95)]
def vis_one(scene, T, G):
    v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
    el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))
    t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)
    return (el >= -7) & (el <= 52) & (dist <= 40) & (t >= dist - 0.05)
V = [np.array([vis_one(sc, T, G) for T in POSE]) for _, sc, G, _, _ in GRIDS]

def evaluate(mids):
    r = []
    for g, (name, _, _, t1, t2) in enumerate(GRIDS):
        c = V[g][mids].sum(0); r.append((np.mean(c >= 1), np.mean(c >= 2), t1, t2))
    ok = all(f1 >= t1 and f2 >= t2 for f1, f2, t1, t2 in r)
    even = np.mean([f2 for _, f2, _, _ in r])
    return ok, even, r

t0 = time.time(); best = {}
for k in (1, 2, 3, 4):
    for combo in itertools.combinations(range(len(SETS)), k):
        mounts = sorted({m for i in combo for m in SETS[i][1]})
        n = len(mounts)
        if n > 12: continue
        ok, even, r = evaluate([MID[m] for m in mounts])
        if ok and (n not in best or even > best[n][0]):
            best[n] = (even, combo, mounts, r)
log(f"searched in {time.time()-t0:.0f} s\n")
names = [g[0] for g in GRIDS]
for n in sorted(best):
    even, combo, mounts, r = best[n]
    log(f"BEST SYMMETRIC with {n} lidars: " + " + ".join(SETS[i][0] for i in combo))
    log("   " + " | ".join(f"{nm}: {f1*100:.1f}% (x2 {f2*100:.0f}%)" for nm, (f1, f2, _, _) in zip(names, r)))
if not best:
    log("no symmetric layout up to 12 lidars meets all requirements"); sys.exit()

n = int(sys.argv[sys.argv.index("--n") + 1]) if "--n" in sys.argv else min(best)
even, combo, mounts, r = best[n]
log(f"\nCHOSEN: {n} lidars ({' + '.join(SETS[i][0] for i in combo)})")
FIX = [POSE[MID[m]] for m in mounts]
lid = Lidar(rng=np.random.default_rng(1)); rng = np.random.default_rng(7)
def place(mesh, xy, tilt):
    m = o3d.geometry.TriangleMesh(mesh)
    m.rotate(rot_zyx(rng.uniform(0, 360), rng.uniform(-30, 30) * tilt, rng.uniform(-30, 30) * tilt), center=(0, 0, 0))
    b = m.get_axis_aligned_bounding_box(); m.translate([xy[0] - b.get_center()[0], xy[1] - b.get_center()[1], -b.min_bound[2]])
    f = OUT / "_t.stl"; m.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(f), m); return f, m
def run(f):
    sc = Scene(HANGAR, f)
    return detect_object([(lid.capture(sc, T, dwell_s=5.0)[0], perturb(T, 0.0015, 0.002, rng), 0.002, 0.002) for T in FIX], str(HANGAR))
small = o3d.io.read_triangle_mesh(str(ROOT / "data/test_objects/small_part_30cm.stl"))
spots = list(rng.uniform([-36, -32], [36, 32], (8, 2))) + [np.array(m[:2]) * 0.97 for m in mounts]
found, pts = 0, []
for xy in spots:
    f, m = place(small, xy, 0); det = run(f)
    good = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - xy) < 1.0 and det['n_obj'] >= 10
    found += good; pts.append(det['n_obj'] if det else 0)
log(f"check 3a: 30 cm part found {found}/{len(spots)} (8 random + {len(mounts)} under-lidar spots); points {pts}")
allok = True
for f in sorted((ROOT / "data/test_objects").glob("*.stl")) + [ROOT / "data/b787_10.stl"]:
    mesh = o3d.io.read_triangle_mesh(str(f))
    ff, m = (f, mesh) if f.stem == "b787_10" else place(mesh, rng.uniform([-30, -25], [30, 25]), 1)
    det = run(ff); tb = m.get_axis_aligned_bounding_box(); ttop = tb.max_bound[2]
    good = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - tb.get_center()[:2]) < 1.0 \
           and abs(det['bmax'][2] - ttop) < 0.5            # the TOP must be seen (crane safety)
    allok &= good
    log(f"check 3b: {f.stem:18s} {'found' if good else 'MISSED'}" +
        (f" ({det['n_obj']:,} pts, {det['n_sensors']} sensors; top seen {det['bmax'][2]:.1f} m vs true {ttop:.1f} m)" if det else ""))
log(f"\nRESULT: {n} lidars symmetric, detection {'PASS' if found == len(spots) and allok else 'FAIL'}")
json.dump({"layout": "symmetric", "sets": [SETS[i][0] for i in combo],
           "lidars": [{"xyz": list(m), "yaw_deg": face(m[0], m[1]), "roll_deg": 180} for m in mounts]},
          open(ROOT / f"config/lidar_layout_symmetric_{n}.json", "w"), indent=1)
(OUT / f"symmetric_{n}.txt").write_text("\n".join(lines)); print("saved", OUT / "symmetric.txt")
