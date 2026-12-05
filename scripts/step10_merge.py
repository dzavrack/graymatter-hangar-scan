"""Step 10: build the deliverable scan.ply from the simulated scan, and score it like GMR would.

  SIMULATOR (may read the object STL): re-takes EVERY logged capture from its TRUE pose at high
      resolution (Zivid decimate 2 = 1224 x 1024 pixels, ~1 mm point spacing at 2.2 m).
      Each capture uses its own fixed random seed, so a capture taken twice is identical.
  AUTONOMY (no STL): places each capture with its ESTIMATED (tracker) pose and merges everything
      on a 3.4 mm grid (autonomy/merge.py). Writes out/step10/scan.ply (binary).
  EVAL (dev only, reads the STL): coverage within 3 mm (THE score), within 100 mm, RMS error.

Memory: the hangar is processed in slabs along x (default 5 m, ~2-3 GB peak). Captures near a slab edge are
re-taken for both slabs (seeded, so identical), and each slab keeps only its own points.
Usage: python3 scripts/step10_merge.py [--npz out/step9/scan9b_2cart.npz] [--stl data/b787_10.stl]
                                       [--decimate 2] [--slab 8] [--out out/step10]"""
import sys, time, argparse, os
from pathlib import Path
import numpy as np, open3d as o3d
from scipy.spatial import cKDTree
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Zivid, _to_world
from autonomy.merge import SlabAccumulator, write_ply_header, GRID

ap = argparse.ArgumentParser()
ap.add_argument("--npz", default=str(ROOT / "out/step9/scan9b_2cart.npz"), help="scan log from step9b (poses)")
ap.add_argument("--stl", default=str(ROOT / "data/b787_10.stl"), help="the TRUE object (simulator + scoring only)")
ap.add_argument("--decimate", type=int, default=2, help="Zivid pixel thinning (1 = full 5 MP, 2 = 1.25 MP)")
ap.add_argument("--slab", type=float, default=5.0, help="slab width along x (m); smaller = less memory")
ap.add_argument("--out", default=str(ROOT / "out/step10"))
A = ap.parse_args()
OUT = Path(A.out); OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s, flush=True); lines.append(s)
T0 = time.time()

D = np.load(A.npz)
PT, PE = D["poses_true"], D["poses_est"]                               # TRUE pose (sim only) / ESTIMATED pose (autonomy)
log(f"captures in the scan log: {len(PT):,}  ({A.npz})")
scene = Scene(ROOT / "data/Hangar_model.stl", A.stl)                   # SIM: hangar + object
zivid = Zivid(decimate=A.decimate)
cam_x = PT[:, 0, 3]                                                    # camera x positions (to find captures per slab)
FLOOR_CUT = 0.008                                                      # m: points this close to the floor plane are floor (hangar map)
REACH = 2.7 + 1.0                                                      # a capture's points lie within ~2.7 m of the camera (+ margin)

# ---- EVAL setup (dev only): true surface samples + distance engine ----
mesh = scene.object
o3d.utility.random.seed(0)
S = np.asarray(mesh.sample_points_uniformly(2_000_000).points)          # 2 M samples, uniform by area
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
area = mesh.get_surface_area()
covered = np.zeros(len(S), bool); within100 = np.zeros(len(S), bool)
sq_sum, n_acc, n_far, rng = 0.0, 0, 0, np.random.default_rng(0)

bin_path = OUT / "scan_points.bin"; total = 0
x_lo, x_hi = np.floor(S[:, 0].min()) - 1, np.ceil(S[:, 0].max()) + 1
edges = np.arange(x_lo, x_hi + A.slab, A.slab)
with open(bin_path, "wb") as fbin:
    for s0, s1 in zip(edges[:-1], edges[1:]):
        t_s = time.time()
        idx = np.nonzero((cam_x > s0 - REACH) & (cam_x < s1 + REACH))[0]   # captures that can reach this slab
        acc = SlabAccumulator(); MARGIN = 0.01                           # keep 1 cm extra on each side for scoring only
        for i in idx:
            zivid.rng = np.random.default_rng(int(i))                     # same capture -> same noise in every slab
            p, _ = zivid.capture(scene, PT[i])                            # SIM: picture from the TRUE pose
            w = _to_world(PE[i], p)                                       # AUTONOMY: placed with the TRACKED pose
            acc.add(w[(w[:, 0] >= s0 - MARGIN) & (w[:, 0] < s1 + MARGIN)])
        pts, cnt = acc.result()
        keep = pts[:, 2] > FLOOR_CUT                                     # B41: drop the hangar FLOOR seen around the object
        pts, cnt = pts[keep], cnt[keep]                                  #   (known map, not the object; stray points + RMS)
        own = (pts[:, 0] >= s0) & (pts[:, 0] < s1)                       # this slab's points only -> into the file
        pts[own].tofile(fbin); total += int(own.sum())
        # ---- EVAL (dev only) on this slab ----
        if len(pts):
            m = (S[:, 0] >= s0) & (S[:, 0] < s1)                         # surface samples belonging to this slab
            if m.any():
                d, _ = cKDTree(pts).query(S[m], k=1, distance_upper_bound=0.1, workers=-1)
                covered[m] = d <= 0.003; within100[m] = d <= 0.100
            sub = pts[own][rng.random(int(own.sum())) < min(1.0, 300_000 / max(1, own.sum()))]   # random subset for RMS
            if len(sub):
                dp = rc.compute_distance(o3d.core.Tensor(sub)).numpy().astype(float)
                ok = dp <= 0.100; sq_sum += float((dp[ok] ** 2).sum()); n_acc += int(ok.sum()); n_far += int((~ok).sum())
        log(f"   slab x {s0:+6.1f} .. {s1:+6.1f}: {len(idx):5d} captures -> {int(own.sum()):>12,} points "
            f"(avg {cnt[own].mean() if own.any() else 0:.1f} raw pts per cube) | {time.time() - t_s:.0f} s")

# ---- write the PLY (header needs the count, so header first, then the points streamed in) ----
ply = OUT / "scan.ply"
with open(ply, "wb") as f:
    write_ply_header(f, total)
    with open(bin_path, "rb") as fb:
        while True:
            chunk = fb.read(256 << 20)
            if not chunk: break
            f.write(chunk)
os.remove(bin_path)
size_gb = ply.stat().st_size / 1e9
rms_mm = np.sqrt(sq_sum / max(1, n_acc)) * 1000
log(f"\nscan.ply: {total:,} points on a {GRID*1000:.1f} mm grid | {size_gb:.2f} GB | {ply}")
log(f"SCORE (dev only, vs the true object; surface area {area:,.0f} m2):")
log(f"   coverage within 3 mm  (Brief's score): {covered.mean()*100:.2f} %")
log(f"   coverage within 100 mm (Results page): {within100.mean()*100:.2f} %")
log(f"   RMS point error (sampled, accepted):  {rms_mm:.2f} mm  | points > 100 mm from surface: {n_far / max(1, n_far + n_acc) * 100:.3f} %")
log(f"total {time.time() - T0:.0f} s")
np.save(OUT / "covered_samples.npy", np.c_[S[::20], covered[::20]].astype(np.float32))   # for the coverage graphic
(OUT / "report10.txt").write_text("\n".join(lines))
