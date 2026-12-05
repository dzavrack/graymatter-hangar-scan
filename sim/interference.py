"""V8 · Robot-vs-robot collision check on a SHARED clock (FAQ: collisions with "a different robot").

The floor robot and the crane head run at the same time (each with its own tracker cart), so their
positions must be compared at the same moments. From each robot's motion log (the same log the 3D
viewer plays back) we rebuild where every robot is at time t, and check the distance between their
collision shapes (capsules: base, column/frame, cables, every arm link; carts as a cylinder).
Sampled every STEP seconds plus at every capture. Any overlap is a collision event with its time.
Result in this check: the minimum distance between any two machines over the whole scan."""
import numpy as np
from sim.robots import FloorRobot, CraneHead, TrackerCart
from sim.collision import robot_clearance

STEP = 5.0                                     # s between checks (robots move < 6 m in 5 s; capsules + 0.3 m margin)
HOME_Q = np.array([0, -1.57, 1.57, -1.57, -1.57, 0.0])


def _state(vlog, t, start, crane=False):
    """(base or frame, q) of a robot at time t from its motion log (same rules as the viewer)."""
    q, base = HOME_Q, np.asarray(start, float)
    for e in vlog:                                                      # logs are in time order
        if e["type"] not in ("move", "view"): continue
        if e["t0"] > t: break
        if e["type"] == "move":
            if t < e["t1"]:
                f = (t - e["t0"]) / max(1e-6, e["t1"] - e["t0"])
                if crane:                                                        # crane: straight 3D move frame -> frame
                    return np.asarray(e["frm"]) + f * (np.asarray(e["to"]) - np.asarray(e["frm"])), q
                p = np.asarray(e["path"], float); L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
                s = f * L[-1]; k = min(np.searchsorted(L, s, side="right") - 1, len(p) - 2) if len(p) > 1 else 0
                g = 0 if L[-1] == 0 or len(p) < 2 else (s - L[k]) / max(1e-9, L[k + 1] - L[k])
                xy = p[k] + g * (p[k + 1] - p[k]) if len(p) > 1 else p[0]
                yaw = np.arctan2(*(p[k + 1] - p[k])[::-1]) if len(p) > 1 else base[2]
                return np.array([xy[0], xy[1], yaw]), q
            base = np.asarray(e["to"], float)
        else:
            if t < e["t_cap"]:
                f = min(1.0, (t - e["t0"]) / max(1e-6, e["t_cap"] - 0.15 - e["t0"]))
                return np.asarray(e["base"], float), q + f * (np.asarray(e["q"]) - q)
            base, q = np.asarray(e["base"], float), np.asarray(e["q"])
    return base, q


def _cart(vlog, t):
    """Where a tracker cart is PARKED at time t (None while it drives or before its first station).
    Cart drives are only timed in the simulator (1.3 x straight-line distance), not given a path, so a
    drive cannot be placed in space; a real cart uses the same floor path planner as the robot and
    treats parked machines as obstacles. Parked carts - where they spend >95% of the scan - are checked."""
    pos = None
    for e in vlog:
        if e["type"] != "cart": continue
        if e["t0"] > t: break
        pos = None if t < e["t1"] else np.asarray(e["station"], float)   # driving -> None, arrived -> parked here
    return pos


def check(vlog_floor, vlog_crane, t_end, floor_start=(-30, -25, 0), crane_start=(-12, 0, 18.6)):
    """Returns (min clearance m, list of collision events (t, pair, clearance))."""
    caps_t = sorted({round(e["t_cap"], 2) for v in (vlog_floor, vlog_crane) for e in v if e["type"] == "view"})
    times = np.unique(np.r_[np.arange(0, t_end + STEP, STEP), caps_t])
    worst, events = np.inf, []
    for t in times:
        fb, fq = _state(vlog_floor, t, floor_start); cb, cq = _state(vlog_crane, t, crane_start, crane=True)
        fr = FloorRobot(*fb); fr.q = fq; ch = CraneHead(*cb); ch.q = cq
        shapes = {"floor robot": fr.capsules(), "crane head": ch.capsules()}
        for name, vl in (("floor cart", vlog_floor), ("crane cart", vlog_crane)):
            p = _cart(vl, t)
            if p is not None: shapes[name] = TrackerCart(*p).capsules()
        names = list(shapes)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                c = robot_clearance(shapes[names[i]], shapes[names[j]]); worst = min(worst, c)
                if c < 0: events.append((float(t), f"{names[i]} / {names[j]}", float(c)))
    return worst, events
