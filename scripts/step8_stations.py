"""Step 8 follow-up: where on the floor can a tracker cart stand and still see each scanner's T-Mac?
Cart 2 at (5, 14) couldn't see the crane head. This checks every 1 m floor spot for the same two
camera positions from step8_test.py and prints a map. It previews Step 9's station selection.
Map key:  #  cart can't park here (wall, stairs, landing gear, too close to structure)
          .  can park, but sees neither scanner
          F  sees the floor-robot T-Mac only      C  sees the crane-head T-Mac only
          B  sees BOTH (one cart could serve both robots from here)"""
import sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.robots import TrackerCart
from sim.collision import footprint_clear

scene = Scene(ROOT / "data/Hangar_model.stl", ROOT / "data/b787_10.stl", bridge_x=5.0)   # bridge where step8_test left it
TMAC_FLOOR = np.array([5.0, -0.5, 1.0 + 0.1])          # floor-robot camera (1.0 m under the belly) + T-Mac offset
TMAC_CRANE = np.array([5.0, 0.0, 8.04 + 1.3 + 0.1])     # crane-head camera (1.3 m over the fuselage top) + T-Mac offset
MARGIN = 0.30                                           # keep 30 cm from anything when parked

def parkable(x, y):
    if 35.6 <= x <= 40 and 25 <= y <= 35: return False  # stair tower footprint
    return footprint_clear(scene, x, y, radius=0.40, margin=MARGIN)   # ignores the floor (wheels touch it)

xs, ys = np.arange(-39, 40, 1.0), np.arange(-35, 36, 1.0)
grid = {}; best = {"F": None, "C": None, "B": None}
for y in ys:
    for x in xs:
        if not parkable(x, y): grid[x, y] = "#"; continue
        cart = TrackerCart(x, y)
        f, df, _ = cart.can_track(scene, TMAC_FLOOR); c, dc, _ = cart.can_track(scene, TMAC_CRANE)
        s = "B" if f and c else "F" if f else "C" if c else "."
        grid[x, y] = s
        for key, ok, d in (("F", f, df), ("C", c, dc), ("B", f and c, max(df, dc))):
            if ok and (best[key] is None or d < best[key][0]): best[key] = (d, x, y)

print("y \\ x  (every 2 m, -39 .. +39;  top = +y side)")
for y in ys[::-2]:
    print(f"{y:+5.0f}  " + "".join(grid[x, y] for x in xs[::2]))
vals = list(grid.values()); n_ok = len(vals) - vals.count("#")
for k, name in (("F", "floor robot"), ("C", "crane head"), ("B", "both")):
    n = sum(v == k or (k != "B" and v == "B") for v in vals)
    b = best[k]
    print(f"{name:12s}: trackable from {n:5d} of {n_ok} parkable spots ({n / max(n_ok, 1) * 100:4.1f}%)"
          + (f" | closest: ({b[1]:+.0f}, {b[2]:+.0f}) at {b[0]:.1f} m" if b else " | none"))
