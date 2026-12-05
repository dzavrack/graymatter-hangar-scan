"""3-state occupancy map of the space around the detected object (AUTONOMY: sensor data only).

Every voxel (0.25 m cube) is one of:
    UNKNOWN  - no sensor has seen through it yet  -> treated as BLOCKED (robots never enter)
    FREE     - a lidar beam passed through it      -> robots may go here
    OCC      - an object point was measured in it  -> blocked
"Unknown = blocked" is the safety rule: a robot can only move where a sensor has proved
the space is empty. Space hidden behind the aircraft (e.g. under a wing, seen by no lidar)
stays blocked until a robot's own sensors see it.

How FREE is decided (space carving with depth images):
  For each lidar we build a small "depth image" around the sensor: for every 0.5 deg x 0.5 deg
  direction, the SHORTEST range measured in that direction. A voxel is FREE if, in the
  direction of that voxel, the lidar measured a surface clearly BEYOND it (the beam went
  through). Directions with no measurement say nothing (voxel stays unknown).
"""
import numpy as np
from scipy.ndimage import distance_transform_edt

UNKNOWN, FREE, OCC = 0, 1, 2
BIN_DEG = 0.5                                         # depth-image resolution (deg); 0.5 deg = 26 cm at 30 m
NO_ECHO_FREE_M = 35.0                                 # a beam with no echo proves this much free space (40 m spec - 5 m)


class OccupancyMap:
    def __init__(self, bmin, bmax, voxel=0.25, pad=3.0, top_pad=3.0):
        """Grid covering the object's bounding box + 'pad' metres around it, from the floor up."""
        self.v = voxel
        self.lo = np.array([bmin[0] - pad, bmin[1] - pad, 0.0])            # grid corner (floor level)
        hi = np.array([bmax[0] + pad, bmax[1] + pad, bmax[2] + top_pad])   # opposite corner
        self.shape = np.ceil((hi - self.lo) / voxel).astype(int)           # number of voxels along x, y, z
        self.state = np.zeros(self.shape, np.uint8)                        # everything starts UNKNOWN
        self._clear = {}                                                   # cached clearance fields (one per floor setting)

    # ---------- building the map ----------
    def carve(self, origin, pts_world, miss_dirs_world=None, margin=None):
        """Mark voxels FREE that this sensor's beams passed through. origin: sensor position;
        pts_world: ALL its measured points (hangar and object), world frame.
        miss_dirs_world: directions of beams that came back with NO echo. A Mid-360 detects a
        10%-reflective surface out to 40 m, so 'no echo' proves the beam's path is empty for
        the first NO_ECHO_FREE_M (35 m, a 5 m safety margin). Without this, near-horizontal
        beams (which hit the far wall beyond 40 m) would leave the upper hangar 'unknown'."""
        margin = margin if margin is not None else 0.9 * self.v + 0.05    # stay this far in front of the hit
        v = pts_world - origin
        if miss_dirs_world is not None and len(miss_dirs_world):
            v = np.vstack([v, miss_dirs_world * NO_ECHO_FREE_M])          # treat as a 'hit' 35 m away
        r = np.linalg.norm(v, axis=1)
        az, el = self._angles(v, r)                                       # direction of every beam
        nb_az, nb_el = int(360 / BIN_DEG), int(180 / BIN_DEG)
        depth = np.full(nb_az * nb_el, np.inf)                            # inf = no measurement in that direction
        np.minimum.at(depth, az * nb_el + el, r)                          # shortest range per direction bin
        xs = self.lo[0] + (np.arange(self.shape[0]) + 0.5) * self.v       # voxel centre coordinates
        ys = self.lo[1] + (np.arange(self.shape[1]) + 0.5) * self.v
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        for k in range(self.shape[2]):                                    # one horizontal slice at a time (memory)
            z = self.lo[2] + (k + 0.5) * self.v
            c = np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1) - origin
            rc = np.linalg.norm(c, axis=1)
            a, e = self._angles(c, rc)
            d = depth[a * nb_el + e]                                      # what the lidar measured that way
            free = np.isfinite(d) & (rc < d - margin)                     # surface measured beyond the voxel -> empty
            sl = self.state[:, :, k].reshape(-1)                          # view into this slice
            sl[free & (sl != OCC)] = FREE
            self.state[:, :, k] = sl.reshape(self.shape[:2])
        self._clear = {}

    def add_occupied(self, pts_world):
        """Mark voxels that contain measured object points as OCC (wins over FREE)."""
        i = self._index(pts_world); ok = self._inside(i)
        self.state[tuple(i[ok].T)] = OCC; self._clear = {}

    # ---------- questions the planner asks ----------
    def state_at(self, pts):
        """State of the voxel containing each point (points outside the grid count as FREE:
        the grid covers the object plus a 3 m margin; the hangar itself is checked separately)."""
        i = self._index(pts); ok = self._inside(i)
        s = np.full(len(pts), FREE, np.uint8); s[ok] = self.state[tuple(i[ok].T)]
        return s

    def clearance(self, pts, ignore_below_z=None):
        """Distance (m) from each point to the nearest NOT-FREE voxel (unknown or occupied).
        ignore_below_z: treat the voxel layers under this height as free unless OCC
        (floor-robot wheels live in the bottom layer, which lidars only half carve)."""
        key = ignore_below_z
        if key not in self._clear:
            blocked = self.state != FREE
            if key is not None:
                kz = int(np.ceil(key / self.v))
                blocked[:, :, :kz] = self.state[:, :, :kz] == OCC
            dist = distance_transform_edt(~blocked) * self.v - 0.5 * self.v   # metres to nearest blocked voxel
            self._clear[key] = dist
        i = self._index(pts); ok = self._inside(i)
        c = np.full(len(pts), 99.0); c[ok] = self._clear[key][tuple(i[ok].T)]
        return c

    def summary(self):
        n = self.state.size
        return {name: float(np.mean(self.state == s)) for name, s in (("unknown", UNKNOWN), ("free", FREE), ("occupied", OCC))} | {"voxels": n}

    # ---------- helpers ----------
    def _angles(self, v, r):
        az = ((np.degrees(np.arctan2(v[:, 1], v[:, 0])) % 360) / BIN_DEG).astype(int) % int(360 / BIN_DEG)
        el = ((np.degrees(np.arcsin(np.clip(v[:, 2] / np.maximum(r, 1e-9), -1, 1))) + 90) / BIN_DEG).astype(int)
        return az, np.clip(el, 0, int(180 / BIN_DEG) - 1)

    def _index(self, pts): return np.floor((np.asarray(pts) - self.lo) / self.v).astype(int)
    def _inside(self, i): return np.all((i >= 0) & (i < self.shape), axis=1)
