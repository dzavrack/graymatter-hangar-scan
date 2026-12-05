"""Which robot can put the camera at each viewpoint? (AUTONOMY: sensor-built maps only)

For each viewpoint (camera position + direction):
  floor robot: try base positions on rings around the camera (behind it first), solve the
               UR10e inverse kinematics, then check the whole robot against the maps.
  crane head : hang the frame above/behind the camera, solve IK for the inverted arm, check.
Collision checks use ONLY: the occupancy map (built from lidar data; unknown = blocked)
and the hangar map (hangar STL without its floor; floor objects are in the occupancy map).
Robot kinematics/shapes come from sim/robots.py (robot data, not object data)."""
import numpy as np
import open3d as o3d
from shared.hangar_geometry import split_hangar
from sim.robots import FloorRobot, CraneHead, ur10e_ik
from sim.collision import _samples

_SEED = {}                                    # last good joint angles per robot: a good starting guess for the next IK
FLOOR_GAP = 0.05                              # B39: arm/camera never closer than this to the floor (m)
MARGIN_FLOOR, MARGIN_CRANE = 0.15, 0.30      # extra clearance beyond the robot's own shape (m); crane more (sway)
FLOOR_CAM_ZMAX, CRANE_CAM_ZMIN = 2.6, 1.5    # quick filters: who could possibly reach this height
ARM_REACH = 1.30 + 0.12                      # UR10e reach + camera offset (m)


class HangarMap:
    """Distance to the hangar (walls, galleries, stairs, rails) - floor and moving bridge excluded."""
    def __init__(self, hangar_stl):
        fixed, _ = split_hangar(hangar_stl)
        V, F = np.asarray(fixed.vertices), np.asarray(fixed.triangles)
        floor = np.all(np.abs(V[F][:, :, 2]) < 0.01, axis=1)             # triangles lying on z = 0
        m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[~floor]))
        self.rc = o3d.t.geometry.RaycastingScene()
        self.rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    def __call__(self, pts):
        return self.rc.compute_distance(o3d.core.Tensor(np.asarray(pts, np.float32))).numpy()


def robot_clear(caps, occ, hangar, margin, floor_robot):
    """True if every capsule keeps 'margin' from the hangar and from anything not proven free."""
    for k, (a, b, r) in enumerate(caps):
        s = _samples(a, b)
        if floor_robot and k >= 5 and (s[:, 2] - r).min() < FLOOR_GAP: return False   # B39: arm + camera keep 5 cm off the floor
                                                                                        #   (caps 0-4 = base + column, on the floor by design)
        c_occ = occ.clearance(s, ignore_below_z=0.3 if floor_robot else None)
        if (c_occ - r).min() < margin or (hangar(s) - r).min() < margin: return False
    return True


def floor_solution(cam, d, occ, hangar, rng):
    """Find a floor-robot pose (base x, y, yaw + arm joints) that puts the camera at cam looking along d."""
    if cam[2] > FLOOR_CAM_ZMAX: return None
    back = -d[:2] if np.linalg.norm(d[:2]) > 0.2 else np.array([1.0, 0.0])   # horizontal 'behind the camera'
    a0 = np.arctan2(back[1], back[0])
    for r in (0.7, 1.0, 0.45):                                        # base distance from the camera (m)
        for da in np.radians([0, 45, -45, 90, -90, 135, -135, 180]):  # behind first, then around
            bx, by = cam[:2] + r * np.array([np.cos(a0 + da), np.sin(a0 + da)])
            yaw = np.arctan2(cam[1] - by, cam[0] - bx)                # base faces the camera
            fr = FloorRobot(bx, by, yaw)
            if np.linalg.norm(cam - fr.arm_base()[:3, 3]) > ARM_REACH: continue   # out of the arm's reach: skip IK
            if not robot_clear(fr.capsules()[:4], occ, hangar, MARGIN_FLOOR, True): continue   # base alone first (cheap)
            q, ok, _, _ = ur10e_ik(cam, d, fr.arm_base(), q_seed=_SEED.get('floor'), tries=2, rng=rng)
            if not ok: continue
            fr.q = q
            if robot_clear(fr.capsules(), occ, hangar, MARGIN_FLOOR, True): _SEED['floor'] = q; return fr
    return None


def crane_solution(cam, d, occ, hangar, rng):
    """Find a crane-head pose (frame x, y, z + arm joints) for this viewpoint.
    The frame hangs 0.6-0.9 m to the SIDE of the camera (behind it first), 0.3-1.1 m above it.
    (Tested Fri 12:40: with the frame straight above the camera the inverted arm has to fold
    back on itself and IK failed for most down-looking views; offset to the side, every
    sampled view solved on the first try.)"""
    if cam[2] < CRANE_CAM_ZMIN: return None
    dh = d[:2]; a0 = np.arctan2(-dh[1], -dh[0]) if np.linalg.norm(dh) > 0.2 else 0.0   # 'behind the camera'
    for h in (0.6, 0.9):                                              # horizontal offset frame -> camera (m)
        for da in np.radians([0, 90, -90, 180, 45, -45, 135, -135]):  # behind first, then around
            for dz in (0.7, 0.3, 1.1):                                # frame height above the camera (m)
                xy = cam[:2] + h * np.array([np.cos(a0 + da), np.sin(a0 + da)])
                ch = CraneHead(xy[0], xy[1], np.clip(cam[2] + dz, CraneHead.Z_MIN, CraneHead.Z_MAX))
                q, ok, _, _ = ur10e_ik(cam, d, ch.arm_base(), q_seed=_SEED.get('crane'), tries=2, rng=rng)
                if not ok: continue
                ch.q = q
                if robot_clear(ch.capsules(), occ, hangar, MARGIN_CRANE, False): _SEED['crane'] = q; return ch
    return None


def reuse(prev, cam, d, occ, hangar, rng):
    """Try to take this view WITHOUT moving the base/crane: same base or frame as the previous
    view, only the arm moves. Saves a drive or a crane move (the slowest part of the scan)."""
    if prev is None: return None
    name, sol = prev
    if np.linalg.norm(cam - sol.arm_base()[:3, 3]) > ARM_REACH: return None
    rb = FloorRobot(sol.x, sol.y, sol.yaw) if name == "floor" else CraneHead(sol.x, sol.y, sol.z)
    q, ok, _, _ = ur10e_ik(cam, d, rb.arm_base(), q_seed=sol.q, tries=1, rng=rng)
    if not ok: return None
    rb.q = q
    if robot_clear(rb.capsules(), occ, hangar, MARGIN_FLOOR if name == "floor" else MARGIN_CRANE, name == "floor"): return rb
    return None


def assign(cams, dirs, occ, hangar, prefer_floor=True, seed=0, floor_only=None):
    """For every viewpoint: ('floor', FloorRobot) or ('crane', CraneHead) or (None, None).
    Views should arrive in a spatial order (neighbours together): each view first tries to reuse
    the last base/frame position of each robot, so the arm does several views per stop."""
    rng = np.random.default_rng(seed); out = []; last = {"floor": None, "crane": None}
    floor_only = np.zeros(len(cams), bool) if floor_only is None else floor_only
    for c, d, fo in zip(cams, dirs, floor_only):
        res = (None, None)
        for name in (("floor",) if fo else ("floor", "crane")):      # 1) same spot as the previous view?
            sol = reuse(last[name] and (name, last[name]), c, d, occ, hangar, rng)
            if sol is not None: res = (name, sol); break
        if res[0] is None:                                            # 2) a new spot
            order = (floor_solution, crane_solution) if prefer_floor else (crane_solution, floor_solution)
            if fo: order = (floor_solution,)                          # floor-robot-only candidate: never the crane
            for f, name in zip(order, ("floor", "crane") if prefer_floor else ("crane", "floor")):
                sol = f(c, d, occ, hangar, rng)
                if sol is not None: res = (name, sol); break
        if res[0] is not None: last[res[0]] = res[1]
        out.append(res)
        if len(out) % 100 == 0: print(f"      assigned {len(out)}/{len(cams)}", flush=True)
    return out
