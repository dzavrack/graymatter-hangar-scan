"""Where the fixed lidars are installed (TRUE poses, simulator side).

The layout is NOT hand-picked: it comes from config/lidar_layout.json, which is
written by scripts/step6_ilp.py (exact Integer Linear Programming solver).

Mount geometry (from the Step 2 hangar inspection):
  - 12 m gallery deck at z ~12.0 m, inner edge at y = +-30 (long walls), x = +-35.5 (end walls)
  - 6 m gallery deck at z ~6.0 m, same inner edges
  - crane runway beams at z ~19.4-20 m along y = +-35
A Mid-360 is mounted UPSIDE DOWN (roll 180 deg) so its -7..+52 deg band becomes
-52..+7 deg: it looks down and out across the floor.
"""
import json
from pathlib import Path
import numpy as np
from sim.poses import pose

LAYOUT_FILE = Path(__file__).resolve().parents[1] / "config" / "lidar_layout.json"


def fixed_lidar_poses(layout_file=LAYOUT_FILE):
    """Read the chosen layout file and return one 4x4 pose per fixed lidar."""
    data = json.load(open(layout_file))                           # {"lidars": [{"xyz":..., "yaw_deg":..., "roll_deg":...}, ...]}
    return [pose(L["xyz"], yaw_deg=L["yaw_deg"], roll_deg=L["roll_deg"])   # build each lidar's pose
            for L in data["lidars"]]


def crane_sweep_poses(z=18.5, y=0.0, x0=-38.0, x1=38.0, speed_mps=0.5, step_s=0.5):
    """CONSIDERED AND REJECTED (Decision D13): one Mid-360 on the crane head,
    sweeping down the hangar. Kept so the trade study can be re-run.
    Returns (times, poses) for one pass along x at height z.
    speed_mps is an ASSUMED crane travel speed (not given in the brief)."""
    n = int(abs(x1 - x0) / (speed_mps * step_s)) + 1              # number of 0.5 s steps in one pass
    xs = np.linspace(x0, x1, n)                                   # crane positions along the hangar
    return xs / speed_mps - x0 / speed_mps, [pose([x, y, z], yaw_deg=0, roll_deg=180) for x in xs]
