"""Find the MINIMUM number of fixed lidars that still passes the "thorough" checks.

Candidates: Mid-360 mount points every 5 m along the 12 m gallery edge, the 6 m
gallery edge (all four walls) and under the crane runways (19 m). All upside down.
Greedy set cover: add the lidar that sees the most still-unseen grid points,
until the targets are met; then try removing each one (prune).
Targets (checks 1-2): empty hangar seen >= 99.5% at 0.3 m and 3 m; floor around
the 787 seen >= 95%. Then check 3 (detection) is run on the result.
Writes config/lidar_layout.json (the chosen poses)."""
import sys, json, time
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar
from sim.poses import pose, rot_zyx, perturb
from autonomy.detect import detect_object
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)

def facing_centre(x, y): return float(np.degrees(np.arctan2(-y, -x)))
cands = []
for z, edge_y, edge_x, tag in ((12.6, 30.2, 35.2, "gallery12"), (6.6, 30.2, 35.2, "gallery6")):
    for x in np.arange(-35, 36, 5.0):
        for y in (-edge_y, edge_y): cands.append((tag, [float(x), y, z]))
    for y in np.arange(-25, 26, 5.0):
        for x in (-edge_x, edge_x): cands.append((tag, [x, float(y), z]))
for x in np.arange(-35, 36, 10.0):
    for y in (-34.0, 34.0): cands.append(("runway19", [float(x), y, 19.0]))
P = [pose(c[1], yaw_deg=facing_centre(*c[1][:2]), roll_deg=180) for c in cands]
log(f"{len(P)} candidate mount points")

empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")
xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
Gp = grid(0.3); Gp = Gp[rc.compute_distance(o3d.core.Tensor(Gp.astype(np.float32))).numpy() > 0.5]
SETS = [("empty 0.3 m", empty, grid(0.3), 0.995), ("empty 3 m", empty, grid(3.0), 0.995), ("around 787", plane, Gp, 0.95)]
# Redundancy (David, 9:30): no floor spot should depend on ONE lidar.
# Target: >= 97% of the floor (and of the floor around the 787) seen by >= 2 lidars.
RED = ("--redundancy" in sys.argv)
RED_TARGET = {0: 0.97, 1: 0.97, 2: 0.95}

def vis_one(scene, T, G):
    v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
    el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))
    t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)
    return (el >= -7) & (el <= 52) & (dist <= 40) & (t >= dist - 0.05)

t0 = time.time()
V = [[vis_one(sc, T, G) for T in P] for _, sc, G, _ in SETS]     # V[set][cand] -> bool array
log(f"visibility computed in {time.time()-t0:.0f} s")

def counts(chosen, s):
    return np.sum([V[s][i] for i in chosen], 0) if chosen else np.zeros(len(SETS[s][2]))
def fractions(chosen):
    return [np.mean(counts(chosen, s) >= 1) for s in range(len(SETS))]
def fractions2(chosen):
    return [np.mean(counts(chosen, s) >= 2) for s in range(len(SETS))]
def ok(chosen):
    good = all(f >= SETS[s][3] for s, f in enumerate(fractions(chosen)))
    if RED: good &= all(f >= RED_TARGET[s] for s, f in enumerate(fractions2(chosen)))
    return good
def score(chosen):   # >=1 coverage counts fully; with --redundancy a 2nd view counts too
    return sum(np.mean(np.minimum(counts(chosen, s), 2 if RED else 1)) for s in range(len(SETS)))

chosen = []
while not ok(chosen) and len(chosen) < 20:
    best, gain = None, -1
    for i in range(len(P)):
        if i in chosen: continue
        g = score(chosen + [i])
        if g > gain: best, gain = i, g
    chosen.append(best)
    log(f"  + {cands[best][0]:9s} at {np.round(cands[best][1],1)} -> " + ", ".join(f"{SETS[s][0]} {f*100:.1f}% (>=2: {f2*100:.0f}%)" for s, (f, f2) in enumerate(zip(fractions(chosen), fractions2(chosen)))))
for i in list(chosen):                                            # prune
    trial = [j for j in chosen if j != i]
    if ok(trial): chosen = trial; log(f"  - pruned {cands[i][0]} at {cands[i][1]}")
# ---- optional: keep N lidars, REARRANGE them to maximise 2-lidar coverage (David, 9:32) ----
NFIX = int(sys.argv[sys.argv.index("--count") + 1]) if "--count" in sys.argv else None
if NFIX:
    RED = True                                 # score now values a 2nd view
    def feasible(ch): return all(f >= SETS[s][3] for s, f in enumerate(fractions(ch)))
    def obj(ch):                               # mean of min(views,2)/2 over all grids; must stay feasible
        return score(ch) - (10.0 if not feasible(ch) else 0.0)
    def local_search(ch):
        best = obj(ch); improved = True
        while improved:
            improved = False
            for k in range(len(ch)):
                for i in range(len(P)):
                    if i in ch: continue
                    trial = ch[:k] + [i] + ch[k + 1:]
                    o = obj(trial)
                    if o > best + 1e-9: ch, best, improved = trial, o, True
        return ch, best
    starts = [chosen[:NFIX] if len(chosen) >= NFIX else chosen + [i for i in range(len(P)) if i not in chosen][:NFIX - len(chosen)]]
    rs = np.random.default_rng(11)
    starts += [list(rs.choice(len(P), NFIX, replace=False)) for _ in range(6)]
    results = []
    for k, st in enumerate(starts):
        ch, o = local_search([int(i) for i in st])
        results.append((o, ch))
        log(f"  restart {k}: score {o:.4f}  >=1 " + ", ".join(f"{f*100:.1f}%" for f in fractions(ch))
            + "  >=2 " + ", ".join(f"{f*100:.1f}%" for f in fractions2(ch)))
    chosen = max(results)[1]
    log(f"\nREARRANGED {NFIX}: best of {len(starts)} local searches")
log(f"\n{'REARRANGED SET' if NFIX else 'MINIMUM SET'}{' (with redundancy)' if RED and not NFIX else ''}: {len(chosen)} lidars -> " + ", ".join(f"{SETS[s][0]} {f*100:.1f}% (>=2: {f2*100:.1f}%)" for s, (f, f2) in enumerate(zip(fractions(chosen), fractions2(chosen)))))
for i in chosen: log(f"   {cands[i][0]:9s} {np.round(cands[i][1],1)}")

# ---- check 3: detection on the chosen set ----
FIX = [P[i] for i in chosen]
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
found, pts = 0, []
# 8 random spots + a spot directly under every chosen lidar (its blind spot: the weakest place)
spots = list(rng.uniform([-36, -32], [36, 32], (8, 2))) + [np.array(cands[i][1][:2]) * 0.97 for i in chosen]
for xy in spots:
    f, m = place(small, xy, 0); det = run(f)
    good = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - xy) < 1.0 and det['n_obj'] >= 10
    found += good; pts.append(det['n_obj'] if good else 0)
    if not good:
        log(f"    miss at ({xy[0]:.1f},{xy[1]:.1f}): " + ("nothing found" if det is None else
            f"picked {det['n_obj']} pts at {np.round((det['bmin']+det['bmax'])/2,1)} seen by {det['n_sensors']} sensors, {det['n_clusters']} clusters"))
log(f"\ncheck 3a: 30 cm part found {found}/{len(spots)} (8 random + {len(chosen)} under-lidar blind spots; points: {pts})")
allok = True
for f in sorted((ROOT / "data/test_objects").glob("*.stl")) + [ROOT / "data/b787_10.stl"]:
    mesh = o3d.io.read_triangle_mesh(str(f))
    ff, m = (f, mesh) if f.stem == "b787_10" else place(mesh, rng.uniform([-30, -25], [30, 25]), 1)
    det = run(ff); tb = m.get_axis_aligned_bounding_box(); tc = tb.get_center()
    good = det is not None and np.linalg.norm((det['bmin'] + det['bmax']) / 2 - tc) < 1.0
    allok &= good
    log(f"check 3b: {f.stem:18s} {'found' if good else 'MISSED'}" + (f" ({det['n_obj']:,} pts, {det['n_sensors']} sensors, at {np.round((det['bmin']+det['bmax'])/2,1)}, true {np.round(tc,1)})" if det else ""))
log(f"\nRESULT: {len(chosen)} lidars, check 3 {'PASS' if found == len(spots) and allok else 'FAIL'}")
json.dump({"layout": "optimized", "lidars": [{"mount": cands[i][0], "xyz": cands[i][1],
           "yaw_deg": facing_centre(*cands[i][1][:2]), "roll_deg": 180} for i in chosen]},
          open(ROOT / (f"config/lidar_layout_{NFIX}_rearranged.json" if NFIX else ("config/lidar_layout_redundant.json" if RED else "config/lidar_layout.json")), "w"), indent=1)
(OUT / (f"optimize_{NFIX}_rearranged.txt" if NFIX else ("optimize_redundant.txt" if RED else "optimize.txt"))).write_text("\n".join(lines)); print("saved", OUT / "optimize.txt", "and config/lidar_layout.json")
