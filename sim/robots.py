"""Robot models (SIMULATOR SIDE): UR10e arm, MiR MC250 floor robot, crane head,
MiR250 tracker carts. Kinematics, motion timing from real speeds (Rule 2),
batteries (Rule 3), and simple collision shapes (capsules) for Rule 17.

Conventions: all poses are 4x4 matrices (see sim/poses.py), metres, radians inside.
"""
import numpy as np
from scipy.optimize import least_squares                 # numerical solver used for inverse kinematics
from sim.poses import pose, rot_zyx

# ======================================================================================
# 1. UR10e arm (Universal Robots published DH parameters, e-Series datasheet / UR docs)
# ======================================================================================
UR10E_D = [0.1807, 0.0, 0.0, 0.17415, 0.11985, 0.11655]    # link offsets d (m)
UR10E_A = [0.0, -0.6127, -0.57155, 0.0, 0.0, 0.0]           # link lengths a (m)
UR10E_ALPHA = [np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0]   # link twists (rad)
UR10E_SPEED = np.radians([120, 120, 180, 180, 180, 180])    # max joint speeds (deg/s -> rad/s), UR10e technical specifications
UR10E_ACC = np.radians([180] * 6)                           # joint acceleration used for timing (assumed, conservative)
SPEED_SCALE = 0.5                                           # run at 50% of max near the aircraft (cobot practice)
UR10E_LIMIT = 2 * np.pi                                     # every UR10e joint: +-360 deg
LINK_RADIUS = 0.075                                         # collision capsule radius around each arm link (m)
TOOL_TO_CAM = pose([0.0, 0.0, 0.12])                        # Zivid optical centre 12 cm out from the tool flange (mount)
# Camera convention: the Zivid looks along the TOOL z-axis. Our sensor code looks along local +x,
# so this rotation turns "tool z forward" into "camera x forward".
CAM_AXES = np.eye(4)
CAM_AXES[:3, :3] = np.array([[0, 1, 0],                                   # columns are the camera axes in the tool frame:
                             [0, 0, 1],                                   #   cam x = tool z (looks out of the flange)
                             [1, 0, 0]])                                  #   cam y = tool x, cam z = tool y (right-handed)


def dh(theta, d, a, alpha):
    """Standard Denavit-Hartenberg transform for one joint: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])


def ur10e_fk(q, T_base):
    """Forward kinematics: joint angles q (6) + arm base pose -> list of 7 frames
    (base, joint 1..6 = tool flange). frames[-1] is the tool flange pose in the world."""
    frames = [T_base]
    T = T_base.copy()
    for i in range(6):
        T = T @ dh(q[i], UR10E_D[i], UR10E_A[i], UR10E_ALPHA[i])   # chain each joint's transform
        frames.append(T.copy())
    return frames


def camera_pose(q, T_base):
    """World pose of the Zivid (camera frame: +x = optical axis) for joint angles q."""
    return ur10e_fk(q, T_base)[-1] @ TOOL_TO_CAM @ CAM_AXES


def ur10e_ik(cam_pos, cam_dir, T_base, q_seed=None, tries=12, rng=None):
    """Inverse kinematics: find joint angles so the camera sits at cam_pos looking along cam_dir.
    Only 5 constraints (position + pointing); the roll about the optical axis is left free,
    which gives the solver room. Returns (q, ok, pos_err_m, ang_err_deg)."""
    rng = rng or np.random.default_rng(0)
    cam_dir = np.asarray(cam_dir, float) / np.linalg.norm(cam_dir)
    def resid(q):
        Tc = camera_pose(q, T_base)
        e_pos = Tc[:3, 3] - cam_pos                               # position error (m)
        e_dir = (Tc[:3, 0] - cam_dir) * 0.5                       # pointing error (unitless, ~ radians)
        return np.concatenate([e_pos, e_dir])
    seeds = [np.asarray(q_seed)] if q_seed is not None else []
    seeds += [np.array([0, -1.57, 1.57, -1.57, -1.57, 0]) + rng.uniform(-1.5, 1.5, 6) for _ in range(tries)]
    best = None
    for s in seeds:                                               # several starting guesses -> avoid bad local minima
        r = least_squares(resid, s, bounds=(-UR10E_LIMIT, UR10E_LIMIT), xtol=1e-10, ftol=1e-10)
        if best is None or r.cost < best.cost: best = r
        if r.cost < 1e-10: break
    Tc = camera_pose(best.x, T_base)
    pe = np.linalg.norm(Tc[:3, 3] - cam_pos)
    ae = np.degrees(np.arccos(np.clip(Tc[:3, 0] @ cam_dir, -1, 1)))
    return best.x, (pe < 1e-3 and ae < 0.1), pe, ae               # success = within 1 mm and 0.1 deg


def joint_move_time(q0, q1):
    """Time (s) for a joint move, synchronized so all joints finish together.
    Trapezoidal profile per joint: accelerate, cruise, decelerate (real speed limits x SPEED_SCALE)."""
    dq = np.abs(np.asarray(q1) - np.asarray(q0))
    v, a = UR10E_SPEED * SPEED_SCALE, UR10E_ACC
    t = np.where(dq < v ** 2 / a, 2 * np.sqrt(dq / a), dq / v + v / a)   # triangle profile if short, trapezoid if long
    return float(t.max())                                         # the slowest joint sets the move time


def arm_capsules(frames):
    """Collision shapes: one capsule (segment + radius) between consecutive joint origins."""
    pts = [f[:3, 3] for f in frames]
    return [(pts[i], pts[i + 1], LINK_RADIUS) for i in range(len(pts) - 1)]


# ======================================================================================
# 2. Mobile bases + battery
# ======================================================================================
def trapezoid_time(dist, vmax, amax):
    """Time to travel 'dist' starting and ending at rest, with speed and acceleration limits."""
    if dist <= 0: return 0.0
    if dist < vmax ** 2 / amax: return 2 * np.sqrt(dist / amax)   # never reaches full speed
    return dist / vmax + vmax / amax                              # accelerate, cruise, decelerate


class Battery:
    """Rule 3: state of charge drains with time; robot must recharge below a threshold."""
    def __init__(self, runtime_h, charge_h, reserve=0.20):
        self.runtime_s, self.charge_s, self.reserve = runtime_h * 3600, charge_h * 3600, reserve
        self.soc = 1.0                                            # state of charge, 1.0 = full
    def use(self, seconds):                                       # drain for 'seconds' of operation
        self.soc -= seconds / self.runtime_s
    def needs_charge(self): return self.soc < self.reserve        # go charge below 20%
    def charge_time(self): return (1.0 - self.soc) * self.charge_s   # time to refill from current level


class FloorRobot:
    """MiR MC250: MiR250 base + UR10e on a ~0.84 m top module, carrying Zivid + T-Mac + Mid-360."""
    BASE_SIZE = (0.80, 0.58, 0.30)            # MiR250 footprint L x W x H (m), datasheet
    ARM_MOUNT = np.array([0.20, 0.0, 0.84])   # UR10e base on top of the MC250 module (module height 840 mm)
    VMAX, AMAX = 1.2, 0.5                     # driving speed used (m/s; datasheet max 2.0) and acceleration (m/s^2)
    YAW_RATE = np.radians(45)                 # turning-in-place rate (rad/s), assumed conservative
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw  # base position and heading on the floor
        self.q = np.array([0, -1.57, 1.57, -1.57, -1.57, 0.0])   # arm "home" pose
        self.battery = Battery(runtime_h=4.5, charge_h=1.5)       # MC250 running time 4.5 h; charge 1.5 h (conservative: datasheet 20-80% in 40 min)
    def base_pose(self): return pose([self.x, self.y, 0.0], yaw_deg=np.degrees(self.yaw))
    def arm_base(self): return self.base_pose() @ pose(self.ARM_MOUNT)
    def drive_time(self, x, y, yaw):
        """Turn toward the goal, drive straight, turn to the final heading (simple timing model;
        the planner supplies collision-free paths as a list of such segments)."""
        d = np.hypot(x - self.x, y - self.y)
        head = np.arctan2(y - self.y, x - self.x) if d > 1e-6 else self.yaw
        turn1 = abs((head - self.yaw + np.pi) % (2 * np.pi) - np.pi)
        turn2 = abs((yaw - head + np.pi) % (2 * np.pi) - np.pi)
        return (turn1 + turn2) / self.YAW_RATE + trapezoid_time(d, self.VMAX, self.AMAX)
    def capsules(self):
        """Collision shapes: the base as 4 capsules along its edges + module column + the arm links."""
        B = self.base_pose(); L, W, H = self.BASE_SIZE
        c = [B @ np.array([sx * L / 2, sy * W / 2, H / 2, 1]) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        caps = [(c[i][:3], c[(i + 1) % 4][:3], H / 2 - 0.02) for i in range(4)]   # 2 cm above the floor: wheel/floor contact is planned, not a collision
        caps.append(((B @ np.r_[self.ARM_MOUNT[:2], 0.3, 1])[:3], (B @ np.r_[self.ARM_MOUNT, 1])[:3], 0.20))
        return caps + arm_capsules(ur10e_fk(self.q, self.arm_base()))


class CraneHead:
    """Hook-suspended frame carrying an INVERTED UR10e + Zivid + T-Mac, moved by the hangar's crane.
    Crane speeds are NOT given in the brief: typical overhead-crane values, ASSUMED and labelled."""
    # Crane speeds are not in the brief. Values from the US DoD crane guide spec (UFGS 41 22 13.14):
    # bridge "not to exceed ~750 mm/s" (walking pace); trolley 250-300 mm/s; hoist 10-50 ft/min
    # (0.05-0.25 m/s) for a 3 t hoist. Our head weighs ~0.2 t (far below rating), so the top of
    # the hoist range is used. Was 0.5 / 0.3 / 0.15 m/s until Fri 1:45 PM (Decision D20).
    V_BRIDGE, V_TROLLEY, V_HOIST = 0.75, 0.30, 0.25   # m/s
    A_CRANE = 0.20                                    # m/s^2 (ASSUMED)
    FRAME_SIZE = (1.2, 1.2, 0.6)                      # hook frame (m), tentative design
    Z_MAX, Z_MIN = 18.6, 3.0                          # frame-top height range: just under the bridge (19.5) .. lowest hoist
    def __init__(self, x=-12.0, y=0.0, z=18.6):
        self.x, self.y, self.z = x, y, z              # bridge x, trolley y, frame-top height z
        self.q = np.array([0, -1.57, 1.57, -1.57, -1.57, 0.0])
    def frame_pose(self): return pose([self.x, self.y, self.z])
    def arm_base(self):
        """Arm mounted upside down under the frame: base flips 180 deg about x."""
        return self.frame_pose() @ pose([0, 0, -self.FRAME_SIZE[2]], roll_deg=180)
    def move_time(self, x, y, z):
        """Bridge, trolley and hoist move at the same time; the slowest axis sets the time."""
        return max(trapezoid_time(abs(x - self.x), self.V_BRIDGE, self.A_CRANE),
                   trapezoid_time(abs(y - self.y), self.V_TROLLEY, self.A_CRANE),
                   trapezoid_time(abs(z - self.z), self.V_HOIST, self.A_CRANE))
    def capsules(self):
        F = self.frame_pose(); w, _, h = self.FRAME_SIZE
        caps = [((F @ np.array([-w / 2, 0, -h / 2, 1]))[:3], (F @ np.array([w / 2, 0, -h / 2, 1]))[:3], h / 2)]
        caps.append(((F @ np.array([0, 0, 0, 1]))[:3], np.array([self.x, self.y, 19.3]), 0.03))   # hoist ropes (stop 20 cm below the bridge: rope/trolley contact is by design)
        return caps + arm_capsules(ur10e_fk(self.q, self.arm_base()))


class TrackerCart:
    """MiR250 carrying a Leica AT960 on a stand. The tracker head is ~1.6 m above the floor."""
    HEAD_HEIGHT = 1.6                          # laser exit height (m), stand + tracker (assumed)
    TMAC_RANGE = 30.0                          # max 6-DOF range with a T-Mac (m), Leica spec
    VMAX, AMAX = 1.2, 0.5
    def __init__(self, x=0.0, y=0.0):
        self.x, self.y = x, y
        self.battery = Battery(runtime_h=13.0, charge_h=1.5)    # MiR250: 13 h at full load; charge 1.5 h (conservative: datasheet 10-90% in 70 min)
    def head(self): return np.array([self.x, self.y, self.HEAD_HEIGHT])
    def capsules(self):
        return [(np.array([self.x, self.y, 0.42]), np.array([self.x, self.y, self.HEAD_HEIGHT]), 0.40)]   # bottom 2 cm above floor
    def can_track(self, scene, target):
        """Can this tracker measure a T-Mac at 'target'? In range AND clear line of sight."""
        v = np.asarray(target) - self.head(); d = np.linalg.norm(v)
        if d > self.TMAC_RANGE: return False, d, "out of range"
        t, _, _ = scene.cast(self.head()[None], (v / d)[None])
        return (t[0] >= d - 0.15), d, ("clear" if t[0] >= d - 0.15 else "blocked")
