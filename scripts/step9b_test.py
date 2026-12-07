"""Step 9b: the FULL scan of the 787, simulated: plan -> route -> track -> capture -> re-plan.

AUTONOMY (sensor data only): perceive (lidars) -> surface patches (+ noise filter + inferred
undersides) -> views with repair loop -> stops -> scan order -> tracker cart blocks.
SIMULATOR: executes it: true robot poses with positioning error, collisions vs the true scene,
tracker line of sight, Zivid captures, batteries, timing.
AUTONOMY again: from the captures, mark what is really imaged, find NEW surface the lidars never
saw, drop wrong underside guesses -> next round. Up to 3 rounds.
TEST ONLY at the end: how much of the true 787 surface was imaged, and where the gaps are.
Usage: python3 scripts/step9b_test.py [--carts 2|1] [--rounds 3]"""
import sys, time, json, argparse
from pathlib import Path
import numpy as np, open3d as o3d
from scipy.spatial import cKDTree
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
from sim.scene import Scene
from sim.sensors import Zivid
from sim.robots import FloorRobot, CraneHead, trapezoid_time
from sim.execute import execute, CHARGER
from sim.interference import check as robots_clear, interlock
from autonomy.reach import ARM_REACH
from shared.hangar_geometry import BRIDGE_BOX
KO_ROBOT = 2.2    # m: cart keep-out round a robot stop = arm reach 1.42 + mount 0.2 + cart radius 0.4 + 0.2 margin
KO_CART = 1.4     # m: between the two carts' stations = 2 x cart radius 0.4 + 0.6 margin
KO_DRIVE = 1.1    # m: floor robot path keep-out round a parked cart = cart 0.4 + robot half-width 0.6 + 0.1
from autonomy.surface import surface_patches, drop_isolated, infer_hidden, box_face_patches
from autonomy.reach import HangarMap
from autonomy.planner import plan_views
from autonomy.route import group_stops, order_tsp, FloorGraph, order_crane, crane_move
from autonomy.tracking import candidate_stations, plan_blocks
from plan_pipeline import perceive
ap = argparse.ArgumentParser(); ap.add_argument("--carts", type=int, default=2, choices=[1, 2])
ap.add_argument("--seed", type=int, default=11, help="random seed for sensor noise and pose errors (V3: repeat with others)")
ap.add_argument("--noise-x", type=float, default=1.0, help="V5 sensitivity: multiply every sensor's noise by this")
ap.add_argument("--track-x", type=float, default=1.0, help="V5 sensitivity: multiply the camera pose (tracker) error by this")
ap.add_argument("--drop-lidar", type=int, default=0, help="V5 sensitivity: remove wall lidar number k (1-9) to simulate a failed sensor")
ap.add_argument("--crane-speed", type=float, default=1.0, help="V5 sensitivity: multiply the crane's bridge/trolley/hoist speeds by this")
ap.add_argument("--rounds", type=int, default=3); ap.add_argument("--out", default=None, help="output folder (default out/step9)"); ap.add_argument("--layout", default=None, help="lidar layout JSON (default config/lidar_layout.json)"); ap.add_argument("--stl", default=str(ROOT / "data/b787_10.stl"))
A = ap.parse_args()
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = Path(A.out) if A.out else ROOT / "out/step9"; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s, flush=True); lines.append(s)
def hms(s): return f"{int(s // 3600)} h {int(s % 3600 // 60):02d} min"
rng = np.random.default_rng(A.seed); T0 = time.time()
# ---- V5 sensitivity knobs (all 1.0 / 0 = the normal run) ----
import sim.sensors as _S, sim.execute as _E, json as _json, tempfile as _tf
for _s in _S.SPEC.values():                                             # sensor noise x noise_x (lidars + Zivid)
    for _k in ("noise_1sigma_m", "noise_1sigma_mm"):
        if isinstance(_s.get(_k), dict) and "sim" in _s[_k]: _s[_k]["sim"] *= A.noise_x
_E.EST_POS_M *= A.track_x; _E.EST_ROT_DEG *= A.track_x                  # tracker / hand-eye error x track_x
for _v in ("V_BRIDGE", "V_TROLLEY", "V_HOIST"): setattr(CraneHead, _v, getattr(CraneHead, _v) * A.crane_speed)
if A.drop_lidar:                                                        # write a layout without lidar k
    _lay = _json.load(open(A.layout or ROOT / "config/lidar_layout.json")); _lay["lidars"].pop(A.drop_lidar - 1)
    _f = Path(_tf.mkdtemp()) / f"layout_minus_L{A.drop_lidar}.json"; _json.dump(_lay, open(_f, "w")); A.layout = str(_f)
KNOBS = dict(seed=A.seed, noise_x=A.noise_x, track_x=A.track_x, drop_lidar=A.drop_lidar, crane_speed=A.crane_speed)
scene = Scene(HANGAR, A.stl)                                            # SIM: hangar + true object
zivid = Zivid(decimate=16, rng=rng)

# ================= AUTONOMY: perception =================
per = perceive(scene, HANGAR, rng, log, layout_file=A.layout); occ = per["occ"]
BRIDGE_CLEAR = BRIDGE_BOX[0][2] - 0.5                                   # 18.9 m: highest object top the crane bridge can pass over
SUF = f"{A.carts}cart" + ("_" + Path(A.layout).stem if A.layout else "")
def refuse(reason):                                                     # clean refusal: no robot moves, reason logged + saved
    log(f"\nREFUSED: {reason}. No robot moved.")
    _json.dump(dict(knobs=KNOBS, stl=str(A.stl), refused=reason), open(OUT / f"summary9b_{SUF}.json", "w"), indent=1)
    (OUT / f"report9b_{SUF}.txt").write_text("\n".join(lines)); sys.exit(0)
if per["bmax"][2] > BRIDGE_CLEAR:
    refuse(f"the object's top ({per['bmax'][2]:.1f} m) reaches the crane bridge (it must stay below {BRIDGE_CLEAR:.1f} m), "
           f"so the crane cannot travel over it safely")
hangar = HangarMap(HANGAR)
P, N = surface_patches(per["pts"], per["org"])
P, N, n_noise = drop_isolated(P, N)
U, UN = infer_hidden(occ, P, N)                                          # hidden, downward-facing surface (hypotheses)
OBJS = per.get("objects") or [dict(bmin=per["bmin"], bmax=per["bmax"])]   # multi-object branch: each object's own box
SMALL_OBJS = [o for o in OBJS if max(o["bmax"][:2] - o["bmin"][:2]) < 2.0]   # B32, per object
SMALL = bool(SMALL_OBJS)                                                 # B32: small object -> sides + top of the detected box
TAKE_TURNS = max(per["bmax"][:2] - per["bmin"][:2]) < 15.0                # B38: both robots would work the same few faces of a
                                                                          #   small object (they met beside a wall): take turns
if SMALL:
    for o in SMALL_OBJS:
        BP, BN = box_face_patches(o["bmin"], o["bmax"]); U = np.vstack([U, BP]); UN = np.vstack([UN, BN])
        log(f"   small object (< 2 m): {len(BP)} side/top guesses added on the detected box so every side gets a view")
hyp = np.r_[np.zeros(len(P), bool), np.ones(len(U), bool)]; P = np.vstack([P, U]); N = np.vstack([N, UN])
log(f"4. surface patches: {len(P):,} ({n_noise} noise patches removed; {len(U):,} inferred hidden/underside patches added) ({time.time()-T0:.0f} s)")
graph = FloorGraph(occ, hangar)
log(f"   floor grid: {graph.ok.mean()*100:.0f}% of the hangar floor proven drivable")
stations = candidate_stations(occ, hangar)
log(f"   tracker station candidates: {len(stations):,}")

def floor_route(a, b):
    L, poly, ok = graph.path(np.asarray(a)[:2], np.asarray(b)[:2])
    return trapezoid_time(L, FloorRobot.VMAX, FloorRobot.AMAX) + (2.0 if L > 0.05 else 0.0), poly   # +2 s turning
def crane_route(a, b):
    tt, _ = crane_move(occ, a, b); return tt, np.array([np.asarray(a)[:2], np.asarray(b)[:2]])

covered = np.zeros(len(P), bool); dropped = np.zeros(len(P), bool)
lid_tree = cKDTree(per["pts"])                                          # lidar points: where surface is known to exist

def patch_covered(P, N, tree, r_sub=0.10, r_pts=0.05, k_min=8):
    """A patch counts as imaged only if its centre AND 4 points 10 cm around it (in the surface
    plane) each have >= 8 capture points within 5 cm. Sub-points with no surface there at all
    (beyond a real edge: no capture or lidar point within 15 cm) are ignored. Catches the thin
    unimaged fringes between neighbouring captures that a single count misses."""
    up = np.where(np.abs(N[:, 2:3]) < 0.9, [[0, 0, 1.0]], [[1.0, 0, 0]])
    u = np.cross(up, N); u /= np.linalg.norm(u, axis=1, keepdims=True); w = np.cross(N, u)
    ok = np.ones(len(P), bool)
    for off in (0 * u, r_sub * u, -r_sub * u, r_sub * w, -r_sub * w):
        q = P + off
        n_cap = tree.query_ball_point(q, r_pts, return_length=True)
        exists = (tree.query_ball_point(q, 0.15, return_length=True) > 0) | (lid_tree.query_ball_point(q, 0.15, return_length=True) > 0)
        ok &= (n_cap >= k_min) | ~exists
    return ok
fr_pos = np.array([*CHARGER, 0.0]); cr_pos = np.array([-12.0, 0.0, 18.6])
fr_batt = FloorRobot().battery
all_caps, all_true, all_est, all_kind, events, polys = [], [], [], [], [], {"floor": [], "crane": []}
cart_stations = {"floor": [], "crane": []}
VLOG = {"floor": [], "crane": []}; CLOUD = []                     # for the 3D viewer
T_total = 0.0; stats = dict(untracked=0, coll=0, worst=np.inf, lost=0, charges=0, wait=0.0, views=0, detours=0, rr=0, rr_min=np.inf)
for rnd in range(1, A.rounds + 1):
    need = ~covered & ~dropped
    if need.sum() == 0 or (rnd > 1 and need.sum() < min(30, 0.05 * len(P))): break   # round 1 always runs; small objects keep going
    log(f"\n=== ROUND {rnd}: {need.sum():,} patches still need imaging ===")
    views, left = plan_views(P, N, occ, hangar, need=need, log=log, seed=rnd * 10, min_gain=1 if rnd == 1 else 15)   # later rounds: only real holes / newly found surface, no slivers
    fv = [v for v in views if v["robot"] == "floor"]; cv = [v for v in views if v["robot"] == "crane"]
    if not views:                                                       # nothing reachable left to image -> done
        log("   no reachable view left for the remaining patches -> scan finished"); break
    # ---- stops + order ----
    fst = group_stops(fv, lambda v: np.array([v["sol"].x, v["sol"].y, v["sol"].yaw]), np.array([0.3, 0.3, 0.35]))
    cst = group_stops(cv, lambda v: np.array([v["sol"].x, v["sol"].y, v["sol"].z]), np.array([0.3, 0.3, 0.3]))
    fo = order_tsp(np.array([s["pos"][:2] for s in fst]).reshape(-1, 2), fr_pos[:2]); fst = [fst[i] for i in fo]
    SC = np.array([1 / CraneHead.V_BRIDGE, 1 / CraneHead.V_TROLLEY, 1 / CraneHead.V_HOIST])   # metres -> seconds per axis
    co = order_tsp(np.array([s["pos"] for s in cst]).reshape(-1, 3) * SC, cr_pos * SC); cst = [cst[i] for i in co]   # tour in 'crane time'
    log(f"   floor robot: {len(fv)} views at {len(fst)} stops | crane head: {len(cv)} views at {len(cst)} stops")
    if rnd == 1:                                                        # ---- PRE-SCAN ASSESSMENT (before any robot moves) ----
        size = per["bmax"] - per["bmin"]; n_pl = len(P); n_left = int(left.sum())
        fl_set = set(np.concatenate([v["patches"] for v in fv]).tolist()) if fv else set()      # pieces the floor robot images
        cr_set = set(np.concatenate([v["patches"] for v in cv]).tolist()) if cv else set()      # pieces the crane images
        fl_p, cr_only = len(fl_set), len(cr_set - fl_set)
        need_crane = len(cv) > 0
        log("   ---------------- PRE-SCAN ASSESSMENT ----------------")
        what = "object" if len(OBJS) == 1 else f"{len(OBJS)} objects, area"
        log(f"   {what}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} m (top at {per['bmax'][2]:.1f} m) | {n_pl:,} surface pieces")
        log(f"   floor robot can image {fl_p / n_pl * 100:.0f}% | crane head needed for {cr_only / n_pl * 100:.0f}% | no reachable view yet {n_left / n_pl * 100:.0f}%")
        log(f"   deploy: floor robot{' + crane head' if need_crane else ' ONLY (crane stays parked)'} | "
            f"tracker carts: {min(A.carts, 1 + int(need_crane) if fv else 1)}")
        log("   -----------------------------------------------------")
    # ---- tracker blocks (capture order = stop order) ----
    def targets(stops, vs): return np.array([vs[i]["cam"] for s in stops for i in s["views"]]).reshape(-1, 3)
    # D24 keep-outs (V8): a cart never parks where a robot's arm can sweep, at the charger, or on the other cart
    f_xy = np.array([s["pos"][:2] for s in fst]).reshape(-1, 2)                    # floor-robot stops
    c_low = np.array([s["pos"][:2] for s in cst if s["pos"][2] - 0.3 - ARM_REACH < 2.2]).reshape(-1, 2)   # crane stops whose arm can reach down to cart/tracker height (2.2 m)
    work = [(f_xy, KO_ROBOT), (c_low, KO_ROBOT), (np.array([CHARGER]), KO_ROBOT)]
    fb, flost = plan_blocks(occ, hangar, stations, targets(fst, fv), fr_pos[:2] + [2, 0], keep_out=work)
    f_cart = np.array([b[0] for b in fb]).reshape(-1, 2)
    cb, clost = plan_blocks(occ, hangar, stations, targets(cst, cv), np.array([-12.0, 10.0]),
                            keep_out=work + [(f_cart, KO_CART)])
    graph.set_avoid(np.r_[f_cart, np.array([b[0] for b in cb]).reshape(-1, 2)], KO_DRIVE)   # floor robot drives around parked carts
    log(f"   tracker stations: floor cart {len(fb)} | crane cart {len(cb)} | views no station can see: {len(flost) + len(clost)} (skipped: no pose without a tracker)")
    cart_stations["floor"] += [b[0].tolist() for b in fb]; cart_stations["crane"] += [b[0].tolist() for b in cb]
    # ================= SIMULATOR: execute both scanners in parallel =================
    fr_start, cr_start = fr_pos.copy(), cr_pos.copy()                   # where each robot starts this round
    rf = execute("floor", fst, fv, scene, zivid, rng, floor_route, fb, fr_pos, 0.0, log, battery=fr_batt)
    rc = execute("crane", cst, cv, scene, zivid, rng, crane_route, cb, cr_pos, 0.0, log)
    if TAKE_TURNS and rf["captures"] and rc["captures"]:                 # B38: small object -> one robot at a time
        from sim.interference import _shift
        _shift(rc, 0.0, rf["t_end"])                                    # crane starts once the floor robot has parked
        log(f"   small object: robots take turns (crane starts after the floor robot parks, +{rf['t_end'] / 60:.0f} min)")
    n_hold, t_hold = interlock(rf, rc, fr_start, cr_start)              # B37: crane holds if it would meet the floor robot
    if n_hold: log(f"   fleet interlock: {n_hold} hold(s), {t_hold / 60:.1f} min in total (the shorter of crane-waits or floor-waits each time)")
    if fst: fr_pos = np.r_[CHARGER, fst[-1]["pos"][2]].astype(float)          # B37: it parks at the charger after each round
    if cst: cr_pos = np.asarray(cst[-1]["pos"], float)
    both = bool(fv) and bool(cv)                                        # 1 cart is enough if only one robot works
    t_round = max(rf["t_end"], rc["t_end"]) if (A.carts == 2 or not both) else rf["t_end"] + rc["t_end"]   # 1 cart serving 2: serial (upper bound)
    log(f"   floor robot: {hms(rf['t_end'])} (drive {hms(rf['t_move'])}, arm {hms(rf['t_arm'])}, waiting for cart {hms(rf['wait_cart'])}, charges {rf['charges']})")
    log(f"   crane head : {hms(rc['t_end'])} (crane moves {hms(rc['t_move'])}, arm {hms(rc['t_arm'])}, waiting for cart {hms(rc['wait_cart'])})")
    log(f"   round time ({A.carts} cart{'s' if A.carts == 2 else ''}): {hms(t_round)} | collisions {rf['collisions'] + rc['collisions']} "
        f"(closest approach {min(rf['worst_clearance'], rc['worst_clearance'])*100:.0f} cm) | tracker lost lock {rf['lost_lock'] + rc['lost_lock']}")
    rr_min, rr_ev = robots_clear(rf["vlog"], rc["vlog"], max(rf["t_end"], rc["t_end"]),   # V8: robots vs each other, same clock
                                 floor_start=fr_start, crane_start=cr_start)
    log(f"   robot-vs-robot (floor robot, crane head, 2 carts on a shared clock): closest {rr_min:.2f} m | collisions {len(rr_ev)}"
        + "".join(f"\n      COLLISION t={e[0]:.0f} s {e[1]} ({e[2]*100:.0f} cm)" for e in rr_ev[:10]))
    stats["rr"] += len(rr_ev); stats["rr_min"] = min(stats["rr_min"], rr_min)
    T_total += t_round
    for k, r in (("floor", rf), ("crane", rc)):
        off = T_total - t_round                                          # this round's start on the global clock
        for e in r["vlog"]:                                              # rounds run back to back: shift each event's times
            VLOG[k].append({f: (round(v + off, 2) if f in ("t0", "t1", "t_cap", "t") else v) for f, v in e.items()})
        CLOUD.append((r["cloud_p"], r["cloud_t"] + T_total - t_round))
        all_caps += r["captures"]; all_true += list(r["poses_true"]); all_est += list(r["poses_est"]); all_kind += [k] * len(r["captures"])
        events += r["events"]; polys[k] += r["polys"]
        stats["untracked"] += r["untracked"]; stats["coll"] += r["collisions"]; stats["worst"] = min(stats["worst"], r["worst_clearance"]); stats["lost"] += r["lost_lock"]
        stats["charges"] += r["charges"]; stats["wait"] += r["wait_cart"]
    stats["views"] += len(views)
    # ================= AUTONOMY: what did the captures show? =================
    pts = np.vstack([c[0] for c in all_caps]); cid = np.concatenate([np.full(len(c[0]), k) for k, c in enumerate(all_caps)])
    corg = np.array([c[1] for c in all_caps])                       # camera position of each capture
    tree = cKDTree(pts)
    covered = patch_covered(P, N, tree)                                 # fully imaged (no fringe holes)?
    looked = np.zeros(len(P), bool)
    for v in views: looked[v["patches"]] = True
    near_any = tree.query_ball_point(P, 0.3, return_length=True)
    dropped |= hyp & looked & (near_any == 0)                           # a guessed surface that wasn't there (looked, saw nothing)
    tp = cKDTree(P); new = np.zeros(len(pts), bool)
    for a in range(0, len(pts), 1_000_000):                             # in chunks (memory)
        b = slice(a, a + 1_000_000)
        dist, nn = tp.query(pts[b], k=4)                                # 4 nearest patches of each capture point
        to_cam = corg[cid[b]] - pts[b]; to_cam /= np.linalg.norm(to_cam, axis=1, keepdims=True)
        facing = np.einsum('ikj,ij->ik', N[nn], to_cam) > 0.2           # patch faces the camera that saw the point
        new[b] = ~np.any((dist < 0.45) & facing, axis=1)                # surface not yet in the model (e.g. a wing
                                                                        #   UNDERSIDE right below a known top skin)
    n_new = 0
    if new.sum() > 50:
        NP, NN = surface_patches(pts[new], corg[cid[new]]); n_new = len(NP)
        if len(NP):
            P = np.vstack([P, NP]); N = np.vstack([N, NN]); hyp = np.r_[hyp, np.zeros(len(NP), bool)]
            covered = np.r_[covered, patch_covered(NP, NN, tree)]
            dropped = np.r_[dropped, np.zeros(len(NP), bool)]
    log(f"   after round {rnd}: imaged {covered.mean()*100:.1f}% of {len(P):,} patches | new patches found from captures: "
        f"{n_new:,} | wrong underside guesses dropped: {dropped.sum()}")

# ================= TEST ONLY: grade against the true surface =================
if not all_caps:                                                        # nothing could be imaged at all
    refuse("no capture was possible (no reachable, tracker-visible view of any surface)")
pts = np.vstack([c[0] for c in all_caps])
mesh = scene.object; mesh.compute_vertex_normals()
pcd = mesh.sample_points_uniformly(300_000, use_triangle_normal=True); TP = np.asarray(pcd.points); TN = np.asarray(pcd.normals)
d, _ = cKDTree(pts).query(TP); img = d < 0.02
down = TN[:, 2] < -0.5
log(f"\nTEST (vs the true object): surface imaged (a capture point within 2 cm): {img.mean()*100:.1f}% of area")
log(f"   by direction: facing up/sideways {img[~down].mean()*100:.1f}% | facing down (undersides) {img[down].mean()*100:.1f}%")
contact = (TN[:, 2] < -0.9) & (TP[:, 2] < 0.03)                         # bottom faces resting ON the floor: no sensor can see them
if contact.any():
    log(f"   {contact.mean()*100:.1f}% of the area rests on the floor (impossible to scan) -> imaged {img[~contact].mean()*100:.1f}% of the SCANNABLE surface")
gap = TP[~img]
if len(gap):
    log(f"   gaps: {len(gap)/len(TP)*100:.1f}% of area | median height {np.median(gap[:,2]):.1f} m | "
        f"undersides higher than 4.8 m: {np.mean((TN[~img,2] < -0.5) & (gap[:,2] > 4.8))*100:.0f}% of the gap")
log(f"\nTOTAL SCAN TIME ({A.carts} tracker cart{'s' if A.carts == 2 else ''}): {hms(T_total)} | captures {len(all_caps):,} | "
    f"collisions {stats['coll']} | robot-vs-robot {stats['rr']} (closest {stats['rr_min']:.2f} m) | tracker lost lock {stats['lost']} | floor-robot charges {stats['charges']}")
log(f"   (plus perception: ~1 min of lidar scans; Step 10 merging runs while scanning)  | compute {time.time()-T0:.0f} s")
log(f"   crane moves with no proven-clear path (went over the top unchecked): {getattr(crane_move, 'unverified', 0)}")
SUF = f"{A.carts}cart" + ("_" + Path(A.layout).stem if A.layout else "")
np.savez_compressed(OUT / f"scan9b_{SUF}.npz", TP=TP[::10], img=img[::10], P=P, covered=covered, dropped=dropped, hyp=hyp,
                    poses_true=np.array(all_true), poses_est=np.array(all_est), kind=np.array(all_kind),
                    floor_path=np.vstack([np.vstack([p, [np.nan, np.nan]]) for p in polys["floor"]]) if polys["floor"] else np.zeros((0, 2)),
                    crane_path=np.vstack([np.vstack([p, [np.nan, np.nan]]) for p in polys["crane"]]) if polys["crane"] else np.zeros((0, 2)),
                    st_floor=np.array(cart_stations["floor"]).reshape(-1, 2), st_crane=np.array(cart_stations["crane"]).reshape(-1, 2), T_total=T_total)
json.dump([dict(t=round(e[0], 2), robot=e[1], what=e[2], data=e[3]) for e in events], open(OUT / f"timeline9b_{SUF}.json", "w"))
json.dump(dict(total_s=T_total, robots=VLOG, stl=str(A.stl), layout=A.layout or "config/lidar_layout.json"), open(OUT / f"viewer_log_{SUF}.json", "w"))
np.savez_compressed(OUT / f"viewer_cloud_{SUF}.npz", p=np.vstack([c[0] for c in CLOUD]) if CLOUD else np.zeros((0, 3)), t=np.concatenate([c[1] for c in CLOUD]) if CLOUD else np.zeros(0))
scn = img[~contact].mean() if contact.any() else img.mean()            # machine-readable summary for run_matrix.py
_json.dump(dict(knobs=KNOBS, stl=str(A.stl), imaged=float(img.mean()), scannable=float(scn), up=float(img[~down].mean()),
                under=float(img[down].mean()) if down.any() else None, total_s=float(T_total), captures=len(all_caps),
                collisions=int(stats["coll"]), robot_vs_robot=int(stats["rr"]), rr_min_m=float(stats["rr_min"]),
                lost_lock=int(stats["lost"]), compute_s=round(time.time() - T0)), open(OUT / f"summary9b_{SUF}.json", "w"), indent=1)
(OUT / f"report9b_{A.carts}cart{'_' + Path(A.layout).stem if A.layout else ''}.txt").write_text("\n".join(lines)); print("saved", OUT)
