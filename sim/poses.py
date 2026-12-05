"""Pose helpers.

Every sensor or robot pose is stored as a 4x4 "homogeneous transform" matrix T,
which converts a point from the object's own (local) frame into the world frame:

    world_point = T[:3,:3] @ local_point + T[:3,3]

  T[:3,:3]  rotation: its COLUMNS are the local x, y, z axes written in world coordinates
  T[:3, 3]  position: where the object's origin sits in the world, in metres

Sensor convention used everywhere in this project:
  local +x = "forward" (camera optical axis / lidar 0-degree azimuth)
  local +z = "up" for the sensor body
"""
import numpy as np                                   # numerical arrays and linear algebra


def rot_zyx(yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0):
    """Build a 3x3 rotation: yaw about z, then pitch about y, then roll about x.
    Positive pitch tips the +x axis DOWN (towards -z), like nodding a head down."""
    y, p, r = np.radians([yaw_deg, -pitch_deg, roll_deg])   # degrees -> radians (pitch sign flipped so + = nose down)
    cz, sz, cy, sy, cx, sx = np.cos(y), np.sin(y), np.cos(p), np.sin(p), np.cos(r), np.sin(r)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])   # rotation about the vertical z axis (heading)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])   # rotation about y (pitch)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])   # rotation about x (roll); roll=180 flips a sensor upside down
    return Rz @ Ry @ Rx                                     # apply roll first, then pitch, then yaw


def pose(xyz, yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0):
    """Make a 4x4 pose from a position and yaw/pitch/roll angles."""
    T = np.eye(4)                                     # start from the identity (no rotation, at the origin)
    T[:3, :3] = rot_zyx(yaw_deg, pitch_deg, roll_deg)  # fill in the rotation
    T[:3, 3] = xyz                                    # fill in the position
    return T


def look_at(eye, target, up=(0, 0, 1)):
    """Pose at 'eye' whose +x axis points at 'target' (used to aim cameras)."""
    eye, target, up = map(lambda v: np.asarray(v, float), (eye, target, up))
    x = target - eye                                  # forward direction = from the camera to what it looks at
    x /= np.linalg.norm(x)                            # make it unit length
    if abs(np.dot(x, up)) > 0.99:                     # looking almost straight up/down: 'up' is ambiguous,
        up = np.array([1.0, 0, 0])                    #   so use world x as the reference instead
    y = np.cross(up, x); y /= np.linalg.norm(y)       # local y = perpendicular to forward and up ("left")
    z = np.cross(x, y)                                # local z = completes a right-handed frame ("up" for the camera)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, eye   # columns = axes, last column = position
    return T


def perturb(T, pos_sigma_m, rot_sigma_deg, rng):
    """Return a copy of T with small random position/rotation error.
    Used to model an ESTIMATED pose (what a tracker, survey or ICP would report)
    as opposed to the TRUE pose that only the simulator knows (Rule 8)."""
    dR = rot_zyx(*rng.normal(0, rot_sigma_deg, 3))    # small random rotation (yaw, pitch, roll each ~N(0, sigma))
    E = np.eye(4)
    E[:3, :3] = T[:3, :3] @ dR                        # true rotation followed by the small error rotation
    E[:3, 3] = T[:3, 3] + rng.normal(0, pos_sigma_m, 3)   # true position plus random x/y/z error
    return E
