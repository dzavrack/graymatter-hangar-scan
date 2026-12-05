"""EXACT minimum lidar layout by Integer Linear Programming (ILP).

This is a "set cover" problem: choose the fewest mount positions so that every
test point in the hangar is seen enough times. An ILP solver finds the true
minimum and PROVES no smaller layout exists among the candidate positions.

  Variables   x_i in {0,1}         is there a lidar at candidate mount i?
  Objective   minimise sum(x_i)    = number of lidars
  Constraints for every test point p:  sum_i  V[i,p] * x_i  >=  k
              (V[i,p] = 1 if candidate i can see point p, else 0)

  Requirements ("thorough"):
    floor (0.3 m), 3 m level, floor around/under the 787  -> seen by >= 2 lidars
    8 m and 15 m levels (tops of tall objects; crane safety) -> seen by >= 1
    floor: >= 2 GOOD views, where a good view = that lidar alone puts >= 6
           expected returns on a 30 x 20 x 10 cm part (physics: point rate x scan
           time / field-of-view solid angle x projected area / range^2).
  Points that NO candidate can see k times are reported and excluded
  (otherwise the problem would be impossible to satisfy).

  Candidates: every 2.5 m along all four walls at FIVE heights:
    6 m catwalk on the railing (6.6 m) / hung under the deck lip (5.6 m)
    12 m catwalk on the railing (12.6 m) / hung under the deck lip (11.6 m)
    crane runway beams (19.0 m)
  --symmetric : force mirror symmetry (each lidar's x-mirror and y-mirror must also be chosen)
  --no-15m    : drop the 15 m level rule   (Fri 3:30 PM: the crane-head lidar now sees the tops
  --no-tall   : drop the 8 m AND 15 m rules  of tall objects, so the wall lidars may not need to)

Solver: HiGHS (open-source, via scipy.optimize.milp).
Writes config/lidar_layout_ilp.json (or _ilp_sym.json) and out/step6/ilp(_sym).txt
"""
import sys, json, time
from pathlib import Path
import numpy as np, open3d as o3d
from scipy.optimize import milp, LinearConstraint, Bounds        # the ILP solver interface
from scipy.sparse import csr_matrix, vstack                      # sparse matrices (most entries are 0)
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene                                      # hangar/787 raycasting (design study, sim side)
from sim.poses import pose
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)                         # print AND keep for the report file
SYM = "--symmetric" in sys.argv                                  # symmetric mode on/off
TLIM = float(sys.argv[sys.argv.index("--time") + 1]) if "--time" in sys.argv else 180.0   # solver time limit (s)
face = lambda x, y: float(np.degrees(np.arctan2(-y, -x)))        # heading that points a lidar at the hangar centre

# ---------------- 1. candidate mount positions ----------------
LEVELS = [("6m-rail", 6.6), ("6m-under", 5.6), ("12m-rail", 12.6), ("12m-under", 11.6)]
cands = []                                                       # (label, x, y, z) for every possible mount
for tag, z in LEVELS:
    for x in np.arange(-35.0, 35.01, 2.5):                       # long walls: every 2.5 m along x
        for y in (-30.2, 30.2): cands.append((tag, round(float(x), 2), y, z))
    for y in np.arange(-27.5, 27.51, 2.5):                       # end walls: every 2.5 m along y
        for x in (-35.2, 35.2):
            if not (x > 0 and y > 24.0): cands.append((tag, x, round(float(y), 2), z))   # skip inside the stair tower
for x in np.arange(-37.5, 37.51, 2.5):                           # crane runway beams on both long walls
    for y in (-34.0, 34.0): cands.append(("runway", round(float(x), 2), y, 19.0))
P = [pose([c[1], c[2], c[3]], yaw_deg=face(c[1], c[2]), roll_deg=180) for c in cands]   # upside-down poses
log(f"{len(cands)} candidate mounts at 5 heights")

# ---------------- 2. test points ----------------
empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")   # empty hangar; hangar + 787 (for shadows)
xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)        # 2 m grid over the whole floor
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])   # that grid at height z
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
Gp = grid(0.3); Gp = Gp[rc.compute_distance(o3d.core.Tensor(Gp.astype(np.float32))).numpy() > 0.5]   # floor points NOT inside the 787

def vis(scene, G, max_d=40.0):
    """Visibility matrix M[i, p] = can candidate i see test point p?"""
    M = np.zeros((len(P), len(G)), bool)
    for i, T in enumerate(P):
        v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]   # direction + distance to each point
        el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))         # elevation angle in the SENSOR frame
        t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)            # first thing the line of sight hits
        M[i] = (el >= -7) & (el <= 52) & (dist <= max_d) & (t >= dist - 0.05)    # in FOV, in range, nothing in the way
    return M

t0 = time.time()
NO15 = "--no-15m" in sys.argv or "--no-tall" in sys.argv; NO8 = "--no-tall" in sys.argv
REQ = [("floor x2", vis(empty, grid(0.3)), 2), ("3 m x2", vis(empty, grid(3.0)), 2)]
if not NO8: REQ.append(("8 m x1", vis(empty, grid(8.0)), 1))      # tall-object levels (crane safety) ...
if not NO15: REQ.append(("15 m x1", vis(empty, grid(15.0)), 1))   # ... unless the crane-head lidar covers them
REQ.append(("around 787 x2", vis(plane, Gp), 2))                  # (name, visibility matrix, k)

# ---------------- 3. physics: expected lidar returns on a small part ----------------
RATE, DWELL = 200_000, 5.0                                       # Mid-360 points per second; search scan time (s)
OMEGA = 2 * np.pi * (np.sin(np.radians(52)) + np.sin(np.radians(7)))   # solid angle of the 360 x 59 deg FOV (steradians)
A_TOP, A_SIDE = 0.30 * 0.20, 0.30 * 0.10                         # the test part's top and side areas (m^2)
GOOD_HITS = 6.0                                                  # a "good view" = >= 6 expected returns from one lidar
# Calibration (10:35): the model predicted >= 24 returns on 99% of the floor for the
# 12-lidar layout, and the real detection test measured >= 28 -> the model matches reality.
# A threshold of 12 per view was far too strict (that proven layout met it on only 76%
# of the floor, so the solver demanded 20 lidars). With 6, two good views guarantee
# >= 12 expected returns (we need >= 10 real points); the proven layout meets it on 99.6%.
Gf = grid(0.1)                                                   # height of the part's top surface
Vf = vis(empty, Gf)
Hm = np.zeros(Vf.shape)                                          # Hm[i, p] = expected returns from lidar i on a part at p
for i, T in enumerate(P):
    v = Gf - T[:3, 3]; r = np.linalg.norm(v, axis=1); s_el = np.abs(v[:, 2]) / r   # range and sin(look-down angle)
    area = A_TOP * s_el + A_SIDE * np.sqrt(1 - s_el ** 2)        # area the lidar "sees": top from above, side from low angles
    Hm[i] = Vf[i] * RATE * DWELL / OMEGA * area / r ** 2         # beams per steradian x solid angle of the part (area / r^2)
log(f"visibility matrices built in {time.time()-t0:.0f} s")

# ---------------- 4. build the ILP constraints ----------------
rows, lbs = [], []                                               # constraint rows and their lower bounds (k)
for name, M, k in REQ:
    reach = M.sum(0)                                             # how many candidates COULD see each point
    keep = reach >= k                                            # points that are possible to satisfy
    log(f"   {name:22s}: {len(reach)} points, {np.sum(~keep)} unreachable by ANY mount ({np.mean(~keep)*100:.2f}%) -> excluded")
    rows.append(csr_matrix(M[:, keep].T.astype(float))); lbs.append(np.full(keep.sum(), k))   # one row per point: sum >= k
Good = Hm >= GOOD_HITS                                           # yes/no "good view" -> keeps the problem pure 0/1 (fast)
reachG = Good.sum(0); keepG = reachG >= 2
log(f"   {'floor 2 good views':22s}: {len(reachG)} points, {np.sum(~keepG)} unreachable by ANY mount ({np.mean(~keepG)*100:.2f}%) -> excluded")
rows.append(csr_matrix(Good[:, keepG].T.astype(float))); lbs.append(np.full(keepG.sum(), 2))   # >= 2 good views per floor point
A = vstack(rows); lb = np.concatenate(lbs)                       # stack every requirement into one big system
cons = [LinearConstraint(A, lb, np.inf)]                         # A @ x >= lb
if SYM:                                                          # symmetric mode: chosen(i) == chosen(mirror of i)
    key = {(round(c[1], 1), round(c[2], 1), c[3]): i for i, c in enumerate(cands)}
    E = []
    for i, c in enumerate(cands):
        for mx, my in ((-1, 1), (1, -1)):                        # mirror across x = 0 and across y = 0
            j = key.get((round(mx * c[1], 1), round(my * c[2], 1), c[3]))
            if j is None:                                        # mirror falls in the stair tower -> can't use mount i
                r = np.zeros(len(cands)); r[i] = 1; E.append((r, 0, 0))
            elif j > i:                                          # x_i - x_j = 0
                r = np.zeros(len(cands)); r[i] = 1; r[j] = -1; E.append((r, 0, 0))
    cons.append(LinearConstraint(np.array([e[0] for e in E]), [e[1] for e in E], [e[2] for e in E]))

# ---------------- 5. solve ----------------
t0 = time.time()
res = milp(c=np.ones(len(cands)),                                # cost: 1 per lidar -> minimise the count
           integrality=np.ones(len(cands)),                      # every x_i must be a whole number...
           bounds=Bounds(0, 1),                                  # ...0 or 1
           constraints=cons, options={"time_limit": TLIM, "disp": True})  # print progress; stop at the time limit
log(f"\nsolver: {res.message} ({time.time()-t0:.0f} s)")
if res.x is None: log("no solution"); sys.exit()
chosen = [i for i in range(len(cands)) if res.x[i] > 0.5]        # the candidates set to 1
gap = getattr(res, "mip_gap", None)                              # 0 = proven optimal
log(f"{'SYMMETRIC ' if SYM else ''}MINIMUM: {len(chosen)} lidars   (optimality {'PROVEN' if res.status == 0 and (gap is None or gap < 1e-6) else 'not proven, gap ' + str(gap)})")
for i in sorted(chosen, key=lambda i: (cands[i][3], cands[i][1], cands[i][2])):
    log(f"   {cands[i][0]:10s} x={cands[i][1]:6.1f}  y={cands[i][2]:6.1f}  z={cands[i][3]:5.1f}")

# ---------------- 6. report + save ----------------
for name, M, k in REQ:
    c = M[chosen].sum(0); log(f"   check {name:22s}: >=k on {np.mean(c >= k)*100:.1f}% of points (min views {c.min()})")
h = Hm[chosen].sum(0); g = Good[chosen].sum(0)
log(f"   check floor good views    : >=2 on {np.mean(g >= 2)*100:.1f}% of points; expected returns on part: min {h.min():.0f}, median {np.median(h):.0f}")
tag = ("ilp_sym" if SYM else "ilp") + ("_notall" if NO8 else "_no15" if NO15 else "") + ("_long" if TLIM > 180 else "")   # variants saved separately
json.dump({"layout": tag, "lidars": [{"mount": cands[i][0], "xyz": [cands[i][1], cands[i][2], cands[i][3]],
           "yaw_deg": face(cands[i][1], cands[i][2]), "roll_deg": 180} for i in chosen]},
          open(ROOT / f"config/lidar_layout_{tag}.json", "w"), indent=1)
(OUT / f"{tag}.txt").write_text("\n".join(lines)); print(f"saved config/lidar_layout_{tag}.json")
