"""Collision detection (Rule 17) - SIMULATOR SIDE.

Every robot is described by capsules (a line segment + a radius) around its parts.
The FAQ allows the simulator to use the object STL for collision checks.
  robot vs scene (hangar, crane bridge, object): distance from points along each capsule axis
                                                 to the nearest mesh surface, minus the radius
  robot vs robot: shortest distance between capsule axes, minus both radii
Clearance < 0  ->  COLLISION (shown in red in the viewer and written to the run log).
"""
import numpy as np

STEP = 0.05                                               # sample capsule axes every 5 cm


def _samples(a, b):
    """Points every STEP metres along segment a-b (both ends included)."""
    n = max(2, int(np.linalg.norm(b - a) / STEP) + 1)
    return a + np.linspace(0, 1, n)[:, None] * (b - a)


def scene_clearance(scene, capsules):
    """Smallest clearance (m) between any capsule and the scene, and which capsule it was."""
    best, which = np.inf, -1
    for k, (a, b, r) in enumerate(capsules):
        c = float(scene.distance(_samples(np.asarray(a, float), np.asarray(b, float))).min()) - r
        if c < best: best, which = c, k
    return best, which


def robot_clearance(caps_a, caps_b):
    """Smallest clearance (m) between two robots' capsules."""
    best = np.inf
    for a0, a1, ra in caps_a:
        pa = _samples(np.asarray(a0, float), np.asarray(a1, float))
        for b0, b1, rb in caps_b:
            pb = _samples(np.asarray(b0, float), np.asarray(b1, float))
            d = np.sqrt(((pa[:, None, :] - pb[None, :, :]) ** 2).sum(-1)).min()   # closest sample pair
            best = min(best, d - ra - rb)
    return best


def footprint_clear(scene, x, y, radius, margin, heights=(0.15, 0.8, 1.6), head_room=1.7, n_dirs=16):
    """Can a round robot of 'radius' park at (x, y) on the floor, keeping 'margin' from everything?
    Unlike scene_clearance() this ignores the floor itself (wheels touch it by design).
    - Horizontal rays at several heights: nothing may be closer than radius + margin.
      (A cart center inside a solid, e.g. a landing-gear tire, also fails: rays hit its inside walls.)
    - One ray straight up: nothing overhead below 'head_room' (e.g. a low wing or the belly)."""
    a = np.linspace(0, 2 * np.pi, n_dirs, endpoint=False)
    d = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], 1)                 # 16 horizontal directions
    for h in heights:
        o = np.tile([x, y, h], (n_dirs, 1))
        t, _, _ = scene.cast(o, d)
        if t.min() < radius + margin: return False
    t, _, _ = scene.cast(np.array([[x, y, 0.05]]), np.array([[0, 0, 1.0]]))
    return t[0] + 0.05 >= head_room
