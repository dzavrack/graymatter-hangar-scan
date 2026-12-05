"""Step 8 check: do the robots work with real kinematics, timing, batteries and collision checks?

1. Floor robot (MiR MC250) drives from its charger to beside the 787, the UR10e aims the
   Zivid UP at the belly (1.0 m standoff), captures. Checks: IK accuracy, clearance, timing,
   point accuracy vs the true surface.
2. Crane head: crane moves the bridge/trolley/hoist over the fuselage, the inverted UR10e
   aims the Zivid DOWN at the top (1.3 m standoff), captures. Same checks.
3. Tracker carts: can each AT960 see its scanner's T-Mac (range <= 30 m, clear line of sight)?
Ground truth is used only to grade (test code)."""
import sys, json, time
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Zivid, _to_world
from sim.robots import FloorRobot, CraneHead, TrackerCart, ur10e_ik, camera_pose, joint_move_time
from sim.collision import scene_clearance, robot_clearance
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step8"; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s); lines.append(s)

scene = Scene(HANGAR, ROOT / "data/b787_10.stl", bridge_x=-12.0)        # crane bridge cut out, at its home position
truth = o3d.t.geometry.RaycastingScene()                                # TEST ONLY: true 787 surface for error checks
truth.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(scene.object))
zivid = Zivid(decimate=4)
timeline = []                                                           # simple run log (time, robot, event, data)
def err_mm(pts_w):
    d = truth.compute_distance(o3d.core.Tensor(pts_w.astype(np.float32))).numpy() * 1000
    return np.sqrt((d ** 2).mean()), d.max(), (d < 3).mean() * 100

# ---------- 1. floor robot ----------
log("== 1. FLOOR ROBOT (MiR MC250 + UR10e + Zivid)")
fr = FloorRobot(x=-30.0, y=-25.0, yaw=0.0)                               # starts at its charger
target_xy = np.array([5.0, -0.5])                                       # spot under the belly to scan
t_up, _, _ = scene.cast(np.array([[*target_xy, 0.05]]), np.array([[0, 0, 1.0]]))
belly = 0.05 + t_up[0]; log(f"   belly height above ({target_xy[0]}, {target_xy[1]}): {belly:.2f} m")
goal = (4.0, -1.3, 0.0)                                                 # where the base parks (beside the spot)
t_drive = fr.drive_time(*goal); fr.x, fr.y, fr.yaw = goal
cam_pos = np.array([*target_xy, belly - 1.0]); cam_dir = np.array([0, 0, 1.0])   # 1.0 m below, looking straight up
q, ok, pe, ae = ur10e_ik(cam_pos, cam_dir, fr.arm_base())
t_arm = joint_move_time(fr.q, q); fr.q = q
log(f"   drive {np.hypot(goal[0]+30, goal[1]+25):.1f} m: {t_drive:.1f} s | IK {'OK' if ok else 'FAILED'} (pos err {pe*1000:.3f} mm, angle err {ae:.4f} deg) | arm move {t_arm:.1f} s")
clr, k = scene_clearance(scene, fr.capsules())
log(f"   clearance to hangar/787: {clr*100:.1f} cm (capsule {k}) -> {'COLLISION' if clr < 0 else 'clear'}")
Tc = camera_pose(fr.q, fr.arm_base())
p, dbg = zivid.capture(scene, Tc); w = _to_world(Tc, p); on = scene.is_object(dbg['gid'])
r, mx, w3 = err_mm(w[on])
log(f"   capture: {len(p):,} pts ({on.mean()*100:.0f}% on 787) | error vs truth RMS {r:.3f} mm, max {mx:.2f} mm, {w3:.1f}% within 3 mm")
fr.battery.use(t_drive + t_arm + zivid.capture_time)
timeline += [(0.0, "floor", "start", [-30, -25]), (t_drive, "floor", "arrive", list(goal)), (t_drive + t_arm, "floor", "capture", Tc[:3, 3].round(3).tolist())]

# ---------- 2. crane head ----------
log("\n== 2. CRANE HEAD (bridge crane + inverted UR10e + Zivid)")
ch = CraneHead(x=-12.0, y=0.0, z=18.6)                                  # parked at home
spot = np.array([5.0, 0.0])
scene.set_bridge_x(spot[0])                                             # bridge moves over the target (geometry follows)
t_dn, _, _ = scene.cast(np.array([[*spot, 18.0]]), np.array([[0, 0, -1.0]]))
top = 18.0 - t_dn[0]; log(f"   fuselage top at ({spot[0]}, {spot[1]}): {top:.2f} m")
frame_z = min(ch.Z_MAX, top + 1.3 + 1.0)                                # frame high enough for the arm to reach 1.3 m above the top
t_crane = ch.move_time(spot[0], 0.8, frame_z); ch.x, ch.y, ch.z = spot[0], 0.8, frame_z
cam_pos2 = np.array([*spot, top + 1.3]); cam_dir2 = np.array([0, 0, -1.0])
q2, ok2, pe2, ae2 = ur10e_ik(cam_pos2, cam_dir2, ch.arm_base())
t_arm2 = joint_move_time(ch.q, q2); ch.q = q2
log(f"   crane move: {t_crane:.1f} s (bridge {abs(spot[0]+12):.0f} m @ 0.5 m/s ASSUMED) | IK {'OK' if ok2 else 'FAILED'} (pos err {pe2*1000:.3f} mm, angle {ae2:.4f} deg) | arm {t_arm2:.1f} s")
clr2, k2 = scene_clearance(scene, ch.capsules())
log(f"   clearance to hangar/bridge/787: {clr2*100:.1f} cm (capsule {k2}) -> {'COLLISION' if clr2 < 0 else 'clear'}")
Tc2 = camera_pose(ch.q, ch.arm_base())
p2, dbg2 = zivid.capture(scene, Tc2); w2 = _to_world(Tc2, p2); on2 = scene.is_object(dbg2['gid'])
r2, mx2, w32 = err_mm(w2[on2])
log(f"   capture: {len(p2):,} pts ({on2.mean()*100:.0f}% on 787) | error vs truth RMS {r2:.3f} mm, max {mx2:.2f} mm, {w32:.1f}% within 3 mm")
rr = robot_clearance(fr.capsules(), ch.capsules())
log(f"   floor robot <-> crane head clearance: {rr:.2f} m")

# ---------- 3. tracker carts ----------
log("\n== 3. TRACKER CARTS (MiR250 + Leica AT960)")
for name, cart, cam in (("cart 1 -> floor robot", TrackerCart(4.0, -14.0), Tc[:3, 3]), ("cart 2 -> crane head", TrackerCart(5.0, 14.0), Tc2[:3, 3])):
    okt, d, why = cart.can_track(scene, cam + np.array([0, 0, 0.1]))   # T-Mac sits ~10 cm beside the camera
    log(f"   {name}: distance {d:.1f} m, line of sight {why} -> {'CAN TRACK' if okt else 'CANNOT TRACK'}")
log(f"\nbattery after this sequence: floor robot {fr.battery.soc*100:.2f}%")
json.dump({"timeline": timeline}, open(OUT / "timeline.json", "w"), indent=1)
(OUT / "report.txt").write_text("\n".join(lines)); print("saved", OUT / "report.txt")
