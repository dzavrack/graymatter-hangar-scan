"""Viewpoint planning with a REPAIR LOOP (AUTONOMY: sensor-built maps only).

1. Candidates + coverage + greedy set cover (autonomy/views.py).
2. Robot assignment with real kinematics + collision checks (autonomy/reach.py).
3. Views no robot can reach are banned, and the greedy cover runs again for the patches
   they were meant to cover, using other candidates (e.g. an angled view instead of a
   straight one). Repeat until nothing improves."""
import numpy as np
from autonomy.views import candidates, coverage, greedy_cover
from autonomy.reach import assign
from autonomy.route import order_tsp


def plan_views(P, N, occ, hangar, need=None, log=print, rounds=3, seed=0, min_gain=1):
    """Returns list of views: dict(cam, dir, robot ('floor'/'crane'), sol (robot object), patches (indices))
    and the boolean mask of patches that no reachable view covers."""
    cams, dirs, stand, n_noroom = candidates(P, N, occ, hangar); fo = candidates.floor_only
    cov = coverage(cams, dirs, P, N)
    need = np.ones(len(P), bool) if need is None else need.copy()
    allowed = np.ones(len(cams), bool); views = []
    for r in range(rounds):
        wgt = np.where(cams[:, 2] <= 2.6, 1.0, 0.5)                          # floor-height views are worth 2x: the floor robot is
        chosen, n_can, n_seen = greedy_cover(cov, len(P), need=need, allowed=allowed, min_gain=min_gain, weight=wgt)   #   much faster than a crane move
        if not chosen: break
        tour = order_tsp(cams[chosen], cams[chosen][0]); chosen = [chosen[k] for k in tour]   # neighbours together
        res = assign(cams[chosen], dirs[chosen], occ, hangar, seed=seed + r, floor_only=fo[chosen])
        bad = 0
        for i, (name, sol) in zip(chosen, res):
            if name is None: allowed[i] = False; bad += 1; continue
            views.append(dict(cam=cams[i], dir=dirs[i], robot=name, sol=sol, patches=cov[i]))
            need[cov[i]] = False                                      # these patches are now taken care of
        log(f"   planning pass {r + 1}: {len(chosen)} views chosen, {bad} unreachable (banned, re-planned) | "
            f"patches still without a reachable view: {need.sum():,}")
        if bad == 0: break
    return views, need
