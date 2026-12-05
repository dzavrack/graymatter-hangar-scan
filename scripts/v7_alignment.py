"""V7 · Cross-platform alignment: do the floor robot's pictures and the crane head's pictures line up?

The two cameras are placed in the hangar frame by DIFFERENT tracker carts at different stations. If a
station were located wrongly, every picture from that block would sit a few mm off - invisible in a
single picture, but visible where the floor robot and the crane photographed the SAME patch of surface.

Measured WITHOUT the true object (only the placed pictures, i.e. what a real system can check):
  1. find picture pairs (one floor, one crane) whose footprints overlap (centres within 0.5 m);
  2. place both with their ESTIMATED (tracker) poses;
  3. for each floor point, fit a small plane to the 10 nearest crane points (within 2 cm) and take the
     point-to-plane distance;
  4. report the median and 95th percentile, and the same numbers for same-platform pairs
     (floor-floor, crane-crane) as the baseline: same-platform gaps come from sensor noise only, so
     floor-crane gaps meaningfully larger than that would mean a registration error between platforms.
A run with TRUE poses (simulator only) is printed alongside to separate noise from pose error.
Usage: python3 scripts/v7_alignment.py [--npz out/step9/scan9b_2cart.npz] [--stl data/b787_10.stl] [--pairs 150]
Time: ~3-6 min."""
import sys, argparse, json, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))

ap = argparse.ArgumentParser()
ap.add_argument("--npz", default=str(ROOT / "out/step9/scan9b_2cart.npz"))
ap.add_argument("--stl", default=str(ROOT / "data/b787_10.stl"))
ap.add_argument("--pairs", type=int, default=150, help="pairs per category")
ap.add_argument("--out", default=str(ROOT / "out/v7_alignment.json"))
A = ap.parse_args()


def p2plane(a, b, k=10, r=0.02):
    """Distance from each point of a to a plane fitted to its k nearest b-points (within r). NaN if too few."""
    if len(a) == 0 or len(b) < k: return np.zeros(0)
    d, j = cKDTree(b).query(a, k=k, distance_upper_bound=r)
    ok = np.isfinite(d).all(1); a, j = a[ok], j[ok]
    if len(a) == 0: return np.zeros(0)
    nb = b[j]; c = nb.mean(1); X = nb - c[:, None]                       # local neighbourhoods, centred
    _, _, vt = np.linalg.svd(X, full_matrices=False); n = vt[:, -1]      # plane normal = least-spread direction
    return np.abs(((a - c) * n).sum(1))


def pick_pairs(cen, kind_a, kind_b, kind, n, rng, max_d=0.5):
    """Up to n (i, j) capture pairs of the given kinds whose footprint centres are within max_d."""
    ia, ib = np.nonzero(kind == kind_a)[0], np.nonzero(kind == kind_b)[0]
    if not len(ia) or not len(ib): return []
    hits = cKDTree(cen[ib]).query_ball_point(cen[ia], max_d)
    pairs = [(i, ib[j]) for i, js in zip(ia, hits) for j in js if ib[j] != i and (kind_a != kind_b or i < ib[j])]
    if len(pairs) > n: pairs = [pairs[k] for k in rng.choice(len(pairs), n, replace=False)]
    return pairs


def stats(d):
    return dict(n_points=int(len(d)), median_mm=round(float(np.median(d)) * 1000, 3) if len(d) else None,
                p95_mm=round(float(np.percentile(d, 95)) * 1000, 3) if len(d) else None)


if __name__ == "__main__":
    from sim.scene import Scene                                          # SIM: takes the pictures
    from sim.sensors import Zivid, _to_world
    t0 = time.time(); rng = np.random.default_rng(7)
    D = np.load(A.npz); PT, PE, kind = D["poses_true"], D["poses_est"], D["kind"]
    scene = Scene(ROOT / "data/Hangar_model.stl", A.stl)
    coarse, fine = Zivid(decimate=32), Zivid(decimate=4)

    def shot(i, z, T):                                                    # picture i (seeded noise) placed with pose T
        z.rng = np.random.default_rng(int(i)); p, _ = z.capture(scene, PT[i]); return _to_world(T[i], p)
    cen = np.array([(lambda w: w.mean(0) if len(w) else np.full(3, 1e6))(shot(i, coarse, PE)) for i in range(len(PT))])   # footprint centre of each picture (coarse; empty -> far away)
    print(f"{len(PT):,} pictures: floor {int((kind == 'floor').sum()):,} | crane {int((kind == 'crane').sum()):,} | centres in {time.time() - t0:.0f} s", flush=True)

    res = {}
    for label, ka, kb in (("floor vs crane (CROSS-PLATFORM)", "floor", "crane"), ("floor vs floor (baseline)", "floor", "floor"),
                          ("crane vs crane (baseline)", "crane", "crane")):
        pairs = pick_pairs(cen, ka, kb, kind, A.pairs, rng)
        d_est, d_true = [], []
        for i, j in pairs:
            d_est.append(p2plane(shot(i, fine, PE), shot(j, fine, PE)))  # what the real system sees
            d_true.append(p2plane(shot(i, fine, PT), shot(j, fine, PT)))  # noise only (sim truth)
        e = np.concatenate(d_est) if d_est else np.zeros(0); t = np.concatenate(d_true) if d_true else np.zeros(0)
        res[label] = dict(pairs=len(pairs), tracked_poses=stats(e), true_poses=stats(t))
        print(f"{label:34s} pairs {len(pairs):4d} | tracked poses: median {res[label]['tracked_poses']['median_mm']} mm, "
              f"95% {res[label]['tracked_poses']['p95_mm']} mm | true poses: median {res[label]['true_poses']['median_mm']} mm", flush=True)
    x = res["floor vs crane (CROSS-PLATFORM)"]["tracked_poses"]; b = res["floor vs floor (baseline)"]["tracked_poses"]
    if x["median_mm"] is not None and b["median_mm"] is not None:
        ok = x["median_mm"] <= 1.5 * b["median_mm"] + 0.2 and x["p95_mm"] <= 3.0
        print(f"\nRESULT: {'PASS' if ok else 'CHECK'} - cross-platform gap {x['median_mm']} mm vs same-platform {b['median_mm']} mm "
              f"(pass: within 1.5x baseline + 0.2 mm, and 95% under 3 mm = the score tolerance)")
        res["pass"] = bool(ok)
    json.dump(res, open(A.out, "w"), indent=1); print(f"saved {A.out} | {time.time() - t0:.0f} s")
