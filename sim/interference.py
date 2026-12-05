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


def check(vlog_floor, vlog_crane, t_end, floor_start=(-30, -25, 0), crane_start=(-12, 0, 18.6), t_start=0.0, first_only=False):
    """Returns (min clearance m, list of collision events (t, pair, clearance)). t_start / first_only: used by
    the interlock below to re-check only from a time on and stop at the first conflict."""
    caps_t = sorted({round(e["t_cap"], 2) for v in (vlog_floor, vlog_crane) for e in v if e["type"] == "view"})
    times = np.unique(np.r_[np.arange(0, t_end + STEP, STEP), caps_t]); times = times[times >= t_start]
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
        if first_only and events: break
    return worst, events


def _shift(r, t_from, dt):
    """Delay everything robot r does from time t_from on by dt seconds (its motion log, events, cloud times)."""
    for e in r["vlog"]:
        if e.get("t0", e.get("t", 0)) < t_from: continue              # before the hold: unchanged
        for k in ("t0", "t1", "t_cap", "t"):
            if k in e: e[k] = round(e[k] + dt, 2)
    r["events"] = [(t + dt if t >= t_from else t, *rest) for t, *rest in r["events"]]
    r["cloud_t"] = np.where(r["cloud_t"] >= t_from, r["cloud_t"] + dt, r["cloud_t"]).astype(np.float32)
    r["t_end"] += dt; r["wait_cart"] = r.get("wait_cart", 0.0); r["interlock_wait"] = r.get("interlock_wait", 0.0) + dt


def interlock(rf, rc, floor_start, crane_start, max_iter=60, gap_m=0.30):
    """B37/B38 · Fleet interlock (a simulated traffic manager, as shared-floor robot fleets use): when the crane
    side (head or cart) and the floor side (robot or cart) would touch, ONE of them holds at the start of its
    current move/view until the other's collision shapes are at least gap_m from it. Whichever hold is
    shorter is used. v1 judged "apart" by base distance (3 m), but next to a wall both arms reached for the
    same face and touched with the bases 3+ m apart. Mutates rf / rc. Returns (number of holds, total hold s)."""
    holds, total, t_from = 0, 0.0, 0.0
    def shapes(name, t):                                                  # collision capsules of a machine at time t
        if name == "floor robot":
            b, q = _state(rf["vlog"], t, floor_start); r = FloorRobot(*b); r.q = q; return r.capsules()
        if name == "crane head":
            b, q = _state(rc["vlog"], t, crane_start, crane=True); r = CraneHead(*b); r.q = q; return r.capsules()
        p = _cart(rf["vlog"] if name == "floor cart" else rc["vlog"], t)
        return None if p is None else TrackerCart(*p).capsules()
    def wait_until_apart(mover, other, t, t_end, stay=90.0):              # first time 'other' is clear of the held mover
        """...and STAYS clear for the next 'stay' seconds (v3: v2 released the hold the moment the two were apart,
        so next to a wall the robots met again 10 s later: 60 short holds and still a contact)."""
        me = shapes(mover, t); t1 = t
        if me is None: return t
        while t1 < t_end:
            ok = True
            for dt in np.arange(0.0, stay + 1e-9, 10.0):
                them = shapes(other, t1 + dt)
                if them is not None and robot_clearance(me, them) <= gap_m: ok = False; break
            if ok: return t1
            t1 += 10.0
        return t_end
    for _ in range(max_iter):
        _, ev = check(rf["vlog"], rc["vlog"], max(rf["t_end"], rc["t_end"]), floor_start, crane_start, t_start=t_from, first_only=True)
        if not ev: break
        a, b = ev[0][1].split(" / "); t_c = ev[0][0]
        if ("crane" in a) == ("crane" in b): break                         # same side (kept apart by D24 keep-outs)
        cr, fl = (a, b) if "crane" in a else (b, a)
        # hold BEFORE the move that brought each robot to the meeting spot (v4): holding a robot that is already
        # parked there (delaying its next picture) leaves it in the way - the wall case did 60 such holds.
        start_c = max([e["t0"] for e in rc["vlog"] if e["type"] == "move" and e["t0"] <= t_c] or [t_c])
        start_f = max([e["t0"] for e in rf["vlog"] if e["type"] == "move" and e["t0"] <= t_c] or [t_c])
        dt_c = wait_until_apart(cr, fl, t_c, rf["t_end"]) - start_c + 10.0     # crane waits (before its move) until the floor side has left
        dt_f = wait_until_apart(fl, cr, t_c, rc["t_end"]) - start_f + 10.0     # floor side waits until the crane has left
        if dt_c <= dt_f: _shift(rc, start_c, max(10.0, dt_c)); t_from = start_c; total += max(10.0, dt_c)
        else:            _shift(rf, start_f, max(10.0, dt_f)); t_from = start_f; total += max(10.0, dt_f)
        holds += 1
    return holds, total
