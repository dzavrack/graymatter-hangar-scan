"""Sensor models (SIMULATOR SIDE).

Each model turns a TRUE sensor pose into the noisy points the real product would
measure. Specs are read from config/sensors.yaml (Rule 2: real FOV, range,
resolution and noise), using the 'sim' noise values = 1.5 x datasheet, because
the brief asks for "realistic tolerances, not best-case values".

Each capture returns points in the SENSOR's own frame. The autonomy pipeline
receives these together with an ESTIMATED pose, never the true pose (Rule 8).
"""
from pathlib import Path
import numpy as np                                   # arrays and random numbers
import yaml                                          # reads config/sensors.yaml

ROOT = Path(__file__).resolve().parents[1]           # project folder
CFG = yaml.safe_load(open(ROOT / "config" / "sensors.yaml"))   # load the sensor spec file
SPEC = {s["id"]: s for s in CFG["sensors"]}          # look up a sensor's specs by its id, e.g. SPEC["zivid"]


def _to_world(T, pts_local):
    """Sensor-frame points -> world-frame points (rotate, then translate)."""
    return pts_local @ T[:3, :3].T + T[:3, 3]


def _to_local(T, pts_world):
    """World-frame points -> sensor-frame points (the inverse of _to_world)."""
    return (pts_world - T[:3, 3]) @ T[:3, :3]


class Lidar:
    """Livox Mid-360: 360 deg horizontal x 59 deg vertical (-7 to +52 deg),
    200,000 points/s, non-repetitive scan pattern. We model the pattern as random
    directions inside the field of view; dwelling longer fills the field more
    densely, which is how the real non-repetitive scan behaves."""

    def __init__(self, spec_id="lidar_fixed", rng=None):
        s = SPEC[spec_id]                                          # this lidar's specs from the YAML file
        self.el_min = np.radians(s["fov_deg"]["vertical_min"])     # lowest beam angle (-7 deg)
        self.el_max = np.radians(s["fov_deg"]["vertical_max"])     # highest beam angle (+52 deg)
        self.r_min = s["range_m"]["min"]                           # closest measurable distance (0.1 m)
        self.r_max = s["range_m"]["max_10pct_reflectivity"]        # max range on a DARK target (40 m) - conservative
        self.rate = s["points_per_second"]                         # 200,000 points per second
        self.sigma = s["noise_1sigma_m"]["sim"]                    # range noise used in the sim (3 cm = 1.5 x 2 cm)
        self.rng = rng or np.random.default_rng(0)                 # random-number generator (seeded = repeatable)

    def directions(self, n):
        """n random beam directions inside the field of view (sensor frame)."""
        az = self.rng.uniform(0, 2 * np.pi, n)                     # azimuth: anywhere around 360 deg
        sl, sh = np.sin(self.el_min), np.sin(self.el_max)          # sample sin(elevation) uniformly so beams are
        el = np.arcsin(self.rng.uniform(sl, sh, n))                #   spread evenly over the band's AREA, not its angle
        return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)   # unit vectors

    def capture(self, scene, T_true, dwell_s=1.0):
        """Simulate dwell_s seconds of scanning from the TRUE pose T_true."""
        n = int(self.rate * dwell_s)                               # number of beams fired in that time
        d_local = self.directions(n)                               # beam directions in the sensor frame
        d_world = d_local @ T_true[:3, :3].T                       # same directions in the world frame
        o = np.repeat(T_true[:3, 3][None], n, 0)                   # every beam starts at the sensor position
        t, nrm, gid = scene.cast(o, d_world)                       # where does each beam hit?
        ok = np.isfinite(t) & (t >= self.r_min) & (t <= self.r_max)   # keep hits inside the measurable range
        cosinc = np.abs(np.sum(nrm * d_world, 1))                  # cos(angle between beam and surface normal)
        ok &= cosinc > np.cos(np.radians(85))                      # drop very grazing hits (> 85 deg): usually lost in reality
        r = t[ok] + self.rng.normal(0, self.sigma, ok.sum())       # measured range = true range + Gaussian noise
        pts_local = d_local[ok] * r[:, None]                       # point = direction x measured range (sensor frame)
        miss = ~np.isfinite(t) | (t > self.r_max)                  # beams fired with NO echo inside the range
        return pts_local, {"gid": gid[ok],                         # gid: which mesh was hit - for TESTS only, never autonomy
                           "miss_dirs": d_local[miss]}             # no-echo directions (sensor frame): the lidar knows
                                                                   #   where it fired; used to carve free space (Step 9)


class Zivid:
    """Zivid 2+ MR130: structured-light 3D area camera. Pinhole model with the real
    field of view (79 x 66 cm at 1.3 m), working range 0.8-2.7 m, 150 ms capture.
    Noise grows with distance squared (how triangulation sensors behave).
    The 5 MP pixel grid is decimated (default 4x) to keep compute sane on a laptop:
    this only thins the output, it never makes the sensor better."""

    def __init__(self, spec_id="zivid", decimate=4, rng=None):
        s = SPEC[spec_id]                                          # Zivid specs from the YAML file
        w, h = s["fov_m_at_1_3m"]                                  # image width/height in metres at 1.3 m
        self.hfov = 2 * np.arctan(w / 2 / 1.3)                     # horizontal field of view (radians)
        self.vfov = 2 * np.arctan(h / 2 / 1.3)                     # vertical field of view (radians)
        px, py = s["resolution_px"]                                # sensor resolution (pixels)
        self.nx, self.ny = px // decimate, py // decimate          # simulated pixel grid (thinned)
        wd = s["working_distance_m"]
        self.z_min, self.z_max = wd["min"], wd["max"]              # usable depth range (0.8 - 2.7 m)
        self.sigma_ref = s["noise_1sigma_mm"]["sim"] / 1000.0      # depth noise at 1.3 m, in metres
        self.max_inc = np.radians(s["max_incidence_deg"])          # steepest usable surface angle (70 deg)
        self.capture_time = s["capture_time_s"]                    # 0.15 s per capture (used for timing)
        self.rng = rng or np.random.default_rng(1)
        u = np.tan(np.linspace(-self.hfov / 2, self.hfov / 2, self.nx))   # one ray per pixel column...
        v = np.tan(np.linspace(-self.vfov / 2, self.vfov / 2, self.ny))   # ...and per pixel row
        U, V = np.meshgrid(u, v)                                   # full pixel grid
        d = np.stack([np.ones_like(U), -U, V], -1).reshape(-1, 3)  # ray directions: +x forward, y left, z up
        self.d_local = d / np.linalg.norm(d, axis=1, keepdims=True)   # make them unit length

    def capture(self, scene, T_true):
        """Take one 3D picture from the TRUE camera pose T_true."""
        d_world = self.d_local @ T_true[:3, :3].T                  # pixel rays in the world frame
        o = np.repeat(T_true[:3, 3][None], len(d_world), 0)        # all rays start at the camera
        t, nrm, gid = scene.cast(o, d_world)                       # where does each pixel's ray hit?
        depth = t * self.d_local[:, 0]                             # distance along the optical axis (what "range" means for a camera)
        ok = np.isfinite(t) & (depth >= self.z_min) & (depth <= self.z_max)   # keep only hits in the working range
        cosinc = np.abs(np.sum(nrm * d_world, 1))                  # cos(angle between ray and surface)
        ok &= cosinc > np.cos(self.max_inc)                        # drop surfaces seen too edge-on (> 70 deg)
        sigma = self.sigma_ref * (depth[ok] / 1.3) ** 2            # noise grows with distance squared
        r = t[ok] + self.rng.normal(0, 1, ok.sum()) * sigma        # measured range = true range + noise
        pts_local = self.d_local[ok] * r[:, None]                  # 3D points in the camera frame
        return pts_local, {"gid": gid[ok]}                         # gid: test/debug only
