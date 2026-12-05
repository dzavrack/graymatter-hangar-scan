"""SIMULATOR: carry out a scanner's ordered stops in the simulated hangar (may use the object).

For every stop and view it:
  - moves the robot (timing from real speeds; driving path from the planner),
  - puts the robot at its TRUE pose = commanded pose + positioning error (base ~1 cm, crane sway ~2 cm),
  - checks collisions of the TRUE robot against the TRUE scene (hangar + object)  [FAQ: required],
  - checks the tracker's TRUE line of sight to the T-Mac (lost lock = re-station, +60 s),
  - takes the Zivid capture from the TRUE camera pose, and hands autonomy the points with the
    ESTIMATED pose (tracker + hand-eye error ~0.3 mm, ~0.003 deg)  [Rule 8: never the true pose],
  - drains the battery and sends the floor robot to charge when needed (Rule 3).
Captures here are thinned (decimate 16) for planning bookkeeping; Step 10 re-takes every logged
TRUE pose at full resolution for the output cloud."""
import numpy as np
from sim.robots import FloorRobot, CraneHead, camera_pose, joint_move_time, trapezoid_time
from sim.collision import scene_clearance
from sim.poses import perturb, pose
from sim.sensors import _to_world

SETTLE_FLOOR, SETTLE_CRANE = 0.3, 3.0       # s, wait after arriving before capturing (crane sway damping ASSUMED)
TMAC_OFFSET = np.array([0, 0, 0.10])        # T-Mac sits ~10 cm from the camera (approximation for line of sight)
CHARGER = (-30.0, -25.0)                    # floor robot charger position (m)
RESTATION_S = 60.0


def true_clearance(scene, caps, kind):
    """Smallest clearance of the TRUE robot to the TRUE scene. For the floor robot, the floor
    itself is ignored (wheels touch it by design): a sample whose nearest surface is the floor
    directly below it is not a collision."""
    from sim.collision import _samples
    best, which = np.inf, -1
    for k, (a, b, r) in enumerate(caps):
        s = _samples(np.asarray(a, float), np.asarray(b, float)); d = scene.distance(s).astype(float)
        if kind == "floor": d = np.where(np.abs(d - s[:, 2]) < 1e-3, np.inf, d)
        c = float(d.min()) - r
        if c < best: best, which = c, k
    return best, which


EST_POS_M, EST_ROT_DEG = 0.0003, 0.003      # camera pose estimate error (tracker + hand-eye), 1 sigma; V5 sensitivity scales these

def execute(kind, stops, views, scene, zivid, rng, route, blocks, start, t0=0.0, log=print, battery=None):
    """kind 'floor' or 'crane'. stops: ordered list of dict(pos, views=[indices into views]).
    route(prev_pos, pos) -> (time s, polyline or None).  blocks: tracker (station, first, last) over
    the capture sequence. Returns dict with timing, captures, events, collisions, polylines."""
    t = t0; q_prev = None; pos = np.asarray(start, float)
    caps, poses_true, poses_est, events, polys = [], [], [], [], []
    vlog, cloud_p, cloud_t = [], [], []                                  # for the 3D viewer: every move/view + a cloud sample
    n_coll, worst, lost, wait_cart, n_charge = 0, np.inf, 0, 0.0, 0
    cap_i = 0; blk = {b[1]: b for b in blocks}; station = None
    tracked = {i for b in blocks for i in range(b[1], b[2] + 1)}          # capture indices some tracker station can see
    untracked = 0
    t_move = t_arm = t_cap = 0.0; t_last = t
    for s in stops:
        # ---- move to the stop ----
        if battery is not None and battery.needs_charge():           # floor robot: go charge first (Rule 3)
            dt1, p1 = route(pos[:2], np.array(CHARGER))               # drive to the charger...
            ch = battery.charge_time(); battery.soc = 1.0; n_charge += 1   # ...charge to full; the normal route below continues
            vlog.append(dict(type="move", t0=round(t, 2), t1=round(t + dt1, 2), path=np.round(p1, 3).tolist(), to=[*CHARGER]))
            vlog.append(dict(type="charge", t0=round(t + dt1, 2), t1=round(t + dt1 + ch, 2)))
            t += dt1 + ch; t_last = t; events.append((t, kind, "charged", float(ch))); polys += [p1]; pos = np.r_[CHARGER, pos[2:]]
        dt, poly = route(pos, s["pos"])
        vlog.append(dict(type="move", t0=round(t, 2), t1=round(t + dt, 2), path=np.round(poly, 3).tolist(),
                         frm=np.round(pos, 3).tolist(), to=np.round(np.asarray(s["pos"], float), 3).tolist()))
        t += dt; t_move += dt; polys.append(poly); pos = np.asarray(s["pos"], float)
        t += SETTLE_FLOOR if kind == "floor" else SETTLE_CRANE
        for vi in s["views"]:
            v = views[vi]; sol = v["sol"]
            if cap_i not in tracked:                                   # B30: no tracker can see this view -> no pose -> skip it
                untracked += 1; events.append((t, kind, "skipped (no tracker line of sight)", int(vi))); cap_i += 1; continue
            # tracker cart: a new block starts at this capture -> cart drives there and re-locates (scanner may wait)
            if cap_i in blk:
                st = blk[cap_i][0]
                drive = 0.0 if station is None else trapezoid_time(1.3 * np.linalg.norm(st - station), 1.2, 0.5)
                cart = drive + 45.0; wait = max(0.0, cart - dt); wait_cart += wait; t += wait; station = st
                events.append((t, kind + "_cart", "station", st.tolist()))
                vlog.append(dict(type="cart", t0=round(t - cart, 2), t1=round(t, 2), station=np.round(st, 2).tolist()))
            # ---- TRUE robot pose (commanded + positioning error) ----
            if kind == "floor":
                rb = FloorRobot(sol.x + rng.normal(0, 0.01), sol.y + rng.normal(0, 0.01), sol.yaw + np.radians(rng.normal(0, 0.3)))
            else:
                rb = CraneHead(sol.x + rng.normal(0, 0.02), sol.y + rng.normal(0, 0.02), sol.z + rng.normal(0, 0.005))
            rb.q = sol.q
            t_a0 = t
            if q_prev is not None: da = joint_move_time(q_prev, sol.q); t += da; t_arm += da
            q_prev = sol.q
            # ---- collision check against the TRUE scene ----
            c, part = true_clearance(scene, rb.capsules(), kind); worst = min(worst, c)
            if c < 0:
                n_coll += 1; events.append((t, kind, "COLLISION", int(part)))
                vlog.append(dict(type="collision", t=round(t, 2), part=int(part), clearance_m=round(float(c), 3)))
            # ---- tracker line of sight (TRUE) ----
            T_true = camera_pose(sol.q, rb.arm_base())
            if station is not None:
                h = np.r_[station, 1.6]; tgt = T_true[:3, 3] + TMAC_OFFSET; d = np.linalg.norm(tgt - h)
                th, _, _ = scene.cast(h[None], ((tgt - h) / d)[None])
                if th[0] < d - 0.15: lost += 1; t += RESTATION_S
            # ---- capture ----
            p, _ = zivid.capture(scene, T_true); t += zivid.capture_time; t_cap += zivid.capture_time
            T_est = perturb(T_true, EST_POS_M, EST_ROT_DEG, rng)              # what the tracker + calibration report
            w = _to_world(T_est, p)
            if len(w):                                                 # thin to one point per 1.5 cm cube (bookkeeping only)
                _, u = np.unique(np.floor(w / 0.015).astype(np.int64), axis=0, return_index=True); w = w[u]
            caps.append((w, T_est[:3, 3])); poses_true.append(T_true); poses_est.append(T_est)
            events.append((t, kind, "capture", T_est[:3, 3].round(3).tolist())); cap_i += 1
            vlog.append(dict(type="view", t0=round(t_a0, 2), t_cap=round(t, 2), q=np.round(sol.q, 5).tolist(),
                             base=[round(rb.x, 4), round(rb.y, 4), round(rb.yaw if kind == "floor" else rb.z, 5)],
                             cam=np.round(T_true[:3, :], 5).ravel().tolist()))
            if len(w):                                                 # ~150 points per capture for the growing cloud
                k = rng.choice(len(w), min(150, len(w)), replace=False); cloud_p.append(w[k].astype(np.float32)); cloud_t.append(np.full(len(k), t, np.float32))
        if battery is not None: battery.use(t - t_last)               # drain for the time spent on this stop
        t_last = t
    if kind == "floor" and stops:                                     # B37: done -> park at the charger, out of the crane's way
        dt, poly = route(pos, np.array(CHARGER))                       #   (an idle robot left at its last stop blocked the crane)
        vlog.append(dict(type="move", t0=round(t, 2), t1=round(t + dt, 2), path=np.round(poly, 3).tolist(),
                         frm=np.round(pos, 3).tolist(), to=[*CHARGER, pos[2]]))
        t += dt; t_move += dt; polys.append(poly); events.append((t, kind, "parked at charger", list(CHARGER)))
    return dict(vlog=vlog, cloud_p=np.vstack(cloud_p) if cloud_p else np.zeros((0, 3), np.float32),
                cloud_t=np.concatenate(cloud_t) if cloud_t else np.zeros(0, np.float32), t_end=t, t_move=t_move, t_arm=t_arm, t_cap=t_cap, wait_cart=wait_cart, captures=caps,
                poses_true=np.array(poses_true), poses_est=np.array(poses_est), events=events, polys=polys,
                collisions=n_coll, worst_clearance=worst, lost_lock=lost, charges=n_charge, untracked=untracked)
