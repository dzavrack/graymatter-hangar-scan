"""The Step 9a planning pipeline as one reusable function (used by try_object.py).

Data flow (Rule 7):  SIMULATOR (knows the object) --sensor points + estimated poses--> AUTONOMY
The function receives a sim Scene only to *simulate sensor captures*; every decision is made
by autonomy/ code from those points and the hangar map."""
import time
import numpy as np
from sim.sensors import Lidar, _to_world
from sim.layout import fixed_lidar_poses
from sim.poses import perturb, pose
from autonomy.detect import foreground, detect_object
from autonomy.occupancy import OccupancyMap, FREE
from autonomy.surface import surface_patches
from autonomy.views import candidates, coverage, greedy_cover
from autonomy.reach import HangarMap, assign

CRANE_LIDAR_Z = 17.9                                      # crane-head lidar height with the head fully raised (m)
CRANE_STOPS = [(-12.0, 0.0), (6.0, 0.0), (24.0, 0.0), (-30.0, 0.0), (-12.0, 18.0), (-12.0, -18.0)]   # home first


def perceive(scene, hangar_stl, rng, log=print, layout_file=None):
    """Steps 1-3: wall lidars -> detection -> occupancy map -> crane-head lidar scans.
    Returns dict(bmin, bmax, occ, pts (object points), org (sensor origin per point)) or None."""
    T0 = time.time(); hs = str(hangar_stl); out = {}
    def t(): return f"({time.time() - T0:.0f} s)"
    lid = Lidar(rng=rng)
    # 1. SIM: wall lidars scan from their TRUE poses; AUTONOMY gets ESTIMATED poses (~1.5 mm, from ICP)
    TRUE = fixed_lidar_poses(layout_file) if layout_file else fixed_lidar_poses(); EST = [perturb(T, 0.0015, 0.002, rng) for T in TRUE]
    caps = [lid.capture(scene, T, dwell_s=5.0) for T in TRUE]   # 5 s: every 0.5 deg direction gets beams (2 s left ~1% gaps)
    scans = [(c[0], Te) for c, Te in zip(caps, EST)]
    det = detect_object(scans, hs)                                    # AUTONOMY: find the object
    if det is None:
        log("1. NOTHING DETECTED - the lidars saw no change from the empty hangar"); return None
    bmin, bmax = det["bmin"], det["bmax"]; objs = det.get("objects", []); out.update(bmin=bmin, bmax=bmax, objects=objs)
    if len(objs) <= 1:
        log(f"1. detected object: box {np.round(bmin, 2)} .. {np.round(bmax, 2)}  size {np.round(bmax - bmin, 2)} m  "
            f"({det['n_obj']:,} pts from {det['n_sensors']} lidars) {t()}")
    else:                                                             # multi-object: list each one; plan around all of them
        log(f"1. detected {len(objs)} objects (all will be scanned, all are obstacles) {t()}")
        for i, o in enumerate(objs, 1):
            c = (o["bmin"] + o["bmax"]) / 2
            log(f"   object {i}: centre x {c[0]:.1f}, y {c[1]:.1f} | size {np.round(o['bmax'] - o['bmin'], 2)} m | "
                f"{o['n_pts']:,} pts from {o['n_sensors']} lidars")
        log(f"   planning area (all objects): box {np.round(bmin, 2)} .. {np.round(bmax, 2)}")
    # 2. AUTONOMY: occupancy map (unknown = blocked)
    occ = OccupancyMap(bmin, bmax); fg_pts, fg_org = [], []
    def add_scan(p, Te, misses, psig, asig):
        occ.carve(Te[:3, 3], _to_world(Te, p), misses @ Te[:3, :3].T)
        w = foreground(p, Te, hs, pose_sigma_m=psig, pose_sigma_deg=asig)
        hi = np.r_[bmax[:2] + 0.5, 19.5]                              # top open to the bridge: the crane lidar may see
        inb = np.all((w > bmin - 0.5) & (w < hi), 1)                  #   higher than the wall lidars measured
        fg_pts.append(w[inb]); fg_org.append(np.repeat(Te[:3, 3][None], inb.sum(), 0)); occ.add_occupied(w[inb])
    for c, Te in zip(caps, EST): add_scan(c[0], Te, c[1]["miss_dirs"], 0.002, 0.002)
    s = occ.summary(); log(f"2. map from wall lidars: free {s['free']*100:.0f}% | unknown {s['unknown']*100:.0f}% {t()}")
    # 3. crane-head lidar: prove-before-move scans from the raised head
    done = 0
    # B33: also scan from above each END of the detected object (if no fixed stop is within 8 m). The fixed stops
    # were symmetric only by accident of the 787's heading: turned 180 deg, its tail fin had no stop near it.
    stops = list(CRANE_STOPS); cy = float(np.clip((bmin[1] + bmax[1]) / 2, -18, 18))
    # v2 (Sat 9:00 AM): straight above an end, a tall vertical part (the fin) is seen only at a grazing
    # angle, so its sides stayed unknown. Scan from 6 m to EACH SIDE of each end instead.
    for xe in (bmin[0] + 2.0, bmax[0] - 2.0):
        for dy in (6.0, -6.0):
            p = (float(np.clip(xe, -32.0, 32.0)), float(np.clip(cy + dy, -30.0, 30.0)))
            if min(np.hypot(p[0] - sx, p[1] - sy) for sx, sy in stops) >= 6.0: stops.append(p)
    for x, y in stops:
        if done and occ.state_at(np.array([[x, y, CRANE_LIDAR_Z]]))[0] != FREE: continue   # not proven free: don't go
        T = pose([x, y, CRANE_LIDAR_Z], roll_deg=180); Te = perturb(T, 0.002, 0.01, rng)
        p, dbg = lid.capture(scene, T, dwell_s=5.0); add_scan(p, Te, dbg["miss_dirs"], 0.002, 0.01); done += 1
    s = occ.summary(); log(f"3. + crane-head lidar ({done} stops): free {s['free']*100:.0f}% | unknown {s['unknown']*100:.0f}% {t()}")
    pts = np.vstack(fg_pts)
    if len(pts) and pts[:, 2].max() > bmax[2]:
        log(f"   object top raised from {bmax[2]:.2f} m (wall lidars) to {pts[:, 2].max():.2f} m (crane-head lidar)")
        out["bmax"] = np.r_[bmax[:2], pts[:, 2].max()]
    out.update(occ=occ, pts=pts, org=np.vstack(fg_org))
    return out


def plan(scene, hangar_stl, rng, sample=0, log=print):
    T0 = time.time()
    def t(): return f"({time.time() - T0:.0f} s)"
    per = perceive(scene, hangar_stl, rng, log)
    if per is None: return None
    out = dict(bmin=per["bmin"], bmax=per["bmax"]); occ, pts, org = per["occ"], per["pts"], per["org"]
    # 4-5. AUTONOMY: surface patches, viewpoints, greedy cover
    P, Nrm = surface_patches(pts, org)
    hangar = HangarMap(hangar_stl)
    cams, dirs, stand, n_noroom = candidates(P, Nrm, occ, hangar)
    cov = coverage(cams, dirs, P, Nrm)
    chosen, _, n_seen = greedy_cover(cov, len(P))
    log(f"4. surface patches {len(P):,} | 5. views chosen {len(chosen):,} covering {n_seen/len(P)*100:.1f}% of patches {t()}")
    # 6. AUTONOMY: which robot takes each view
    pick = np.array(chosen, int)
    if sample and sample < len(pick): pick = rng.choice(pick, sample, replace=False)
    res = assign(cams[pick], dirs[pick], occ, hangar)
    names = np.array([r[0] or "none" for r in res])
    rp = np.array([[r[1].x, r[1].y, r[1].yaw if r[0] == "floor" else r[1].z] if r[1] is not None else [np.nan] * 3 for r in res])
    log(f"6. robot assignment ({len(pick)} views): floor {np.mean(names=='floor')*100:.0f}% | crane {np.mean(names=='crane')*100:.0f}% | "
        f"UNREACHABLE {np.mean(names=='none')*100:.0f}% {t()}")
    # patch -> robot that covers it (floor > crane > none), only over the assigned views
    patch_robot = np.full(len(P), "", dtype="<U5")
    for k, i in enumerate(pick):
        for j in cov[i]:
            cur = patch_robot[j]
            if names[k] == "floor" or (names[k] == "crane" and cur != "floor") or (names[k] == "none" and cur == ""):
                patch_robot[j] = names[k]
    out.update(lidar_pts=pts, P=P, N=Nrm, patch_robot=patch_robot, cams=cams[pick], dirs=dirs[pick],
               robot=names, robot_pose=rp, n_views=len(chosen), sampled=len(pick) < len(chosen), occ=occ)
    return out
