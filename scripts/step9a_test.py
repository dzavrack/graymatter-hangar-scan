"""Step 9a check: from lidar data alone, build the maps and plan the camera viewpoints for the 787.

Pipeline (AUTONOMY parts marked; the simulator only produces sensor data):
 1. Fixed lidars scan (sim) -> detection finds the object (AUTONOMY).
 2. Occupancy map: space carving from every lidar beam; unknown = blocked (AUTONOMY).
 3. Exploration: the floor robot drives a loop AROUND the object (outside it, in free space)
    and its own upright Mid-360 looks up under the wings/belly -> more free space + surface (AUTONOMY).
 4. Coarse surface patches with outward normals (AUTONOMY).
 5. Viewpoint candidates + greedy set cover (AUTONOMY).
 6. Robot assignment: floor robot or crane head, with IK + collision checks against the maps (AUTONOMY).
 7. TEST ONLY: grade against the true 787 surface.
Usage: python3 scripts/step9a_test.py [--sample N]   (N viewpoints for step 6; default 400, 0 = all)"""
import sys, time, argparse
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar, _to_world
from sim.layout import fixed_lidar_poses
from sim.poses import perturb, pose
from autonomy.detect import foreground, detect_object
from autonomy.occupancy import OccupancyMap
from autonomy.surface import surface_patches
from autonomy.views import candidates, coverage, greedy_cover
from autonomy.reach import HangarMap, assign
ap = argparse.ArgumentParser(); ap.add_argument("--sample", type=int, default=400)
ap.add_argument("--no-crane-lidar", action="store_true", help="leave out the proposed Mid-360 on the crane head")
ap.add_argument("--floor-lidar", action="store_true", help="add back the (dropped) Mid-360 on the floor robot, for comparison"); A = ap.parse_args()
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step9"; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""): print(s, flush=True); lines.append(s)
rng = np.random.default_rng(7); T0 = time.time()
scene = Scene(HANGAR, ROOT / "data/b787_10.stl")                        # SIM: hangar + true 787
lid = Lidar(rng=rng)

# ---- 1. fixed lidars + detection ----
TRUE = fixed_lidar_poses(); EST = [perturb(T, 0.0015, 0.002, rng) for T in TRUE]   # autonomy knows poses to ~1.5 mm (Step 6 ICP)
caps = [lid.capture(scene, T, dwell_s=5.0) for T in TRUE]   # 5 s: every 0.5 deg direction gets beams (2 s left ~1% gaps)
scans = [(c[0], Te) for c, Te in zip(caps, EST)]
misses = [c[1]["miss_dirs"] for c in caps]                              # beams with no echo (sensor frame)
det = detect_object(scans, str(HANGAR))
bmin, bmax = det["bmin"], det["bmax"]
log(f"1. detected object: box {np.round(bmin,1)} .. {np.round(bmax,1)}  ({time.time()-T0:.0f} s)")

# ---- 2. occupancy map from the fixed lidars ----
occ = OccupancyMap(bmin, bmax)
fg_pts, fg_org = [], []
for (p, Te), md in zip(scans, misses):
    occ.carve(Te[:3, 3], _to_world(Te, p), md @ Te[:3, :3].T)           # every beam (and every no-echo beam) carves free space
    w = foreground(p, Te, str(HANGAR)); inb = np.all((w > bmin - 0.5) & (w < bmax + 0.5), 1)
    fg_pts.append(w[inb]); fg_org.append(np.repeat(Te[:3, 3][None], inb.sum(), 0))
occ.add_occupied(np.vstack(fg_pts))
s1 = occ.summary()
log(f"2. occupancy after fixed lidars: {s1['voxels']:,} voxels | free {s1['free']*100:.0f}% | unknown {s1['unknown']*100:.0f}% | occupied {s1['occupied']*100:.1f}%  ({time.time()-T0:.0f} s)")

# ---- 3. (optional, DROPPED from the design) exploration loop with a Mid-360 on the floor robot ----
lo, hi = np.maximum(bmin[:2] - 2.0, [-37, -33]), np.minimum(bmax[:2] + 2.0, [37, 33])
loop = []
for t in np.linspace(0, 1, 40, endpoint=False):                          # 40 stops around the box
    per = 2 * (hi - lo).sum(); s = t * per; (w, h) = hi - lo
    if s < w: xy = (lo[0] + s, lo[1])
    elif s < w + h: xy = (hi[0], lo[1] + s - w)
    elif s < 2 * w + h: xy = (hi[0] - (s - w - h), hi[1])
    else: xy = (lo[0], hi[1] - (s - 2 * w - h))
    if not (xy[0] > 35.0 and xy[1] > 24.0): loop.append(xy)            # skip the stair tower corner
mob = Lidar(rng=rng)
for xy in (loop if A.floor_lidar else []):
    T = pose([xy[0], xy[1], 0.45]); Te = perturb(T, 0.005, 0.05, rng)    # robot pose known to ~5 mm (tracker/odometry)
    p, dbg = mob.capture(scene, T, dwell_s=1.0)
    occ.carve(Te[:3, 3], _to_world(Te, p), dbg["miss_dirs"] @ Te[:3, :3].T)
    w = foreground(p, Te, str(HANGAR), pose_sigma_m=0.005, pose_sigma_deg=0.05); inb = np.all((w > bmin - 0.5) & (w < bmax + 0.5), 1)
    fg_pts.append(w[inb]); fg_org.append(np.repeat(Te[:3, 3][None], inb.sum(), 0)); occ.add_occupied(w[inb])
s2 = occ.summary()
log(f"3. floor-robot lidar {'ON' if A.floor_lidar else 'OFF (dropped)'}: free {s2['free']*100:.0f}% | unknown {s2['unknown']*100:.0f}% | occupied {s2['occupied']*100:.1f}%  ({time.time()-T0:.0f} s)")

# ---- 3b. crane head's own lidar (Mid-360 under the hook frame, 17.9 m when raised; approved) ----
# The fixed lidars (12.6 m) can't see above ~16-17 m, so the space the crane head and its ropes
# move through would stay 'unknown' (= blocked). The head scans from its raised position and
# only moves to a spot its scans have already proven free ("prove before move").
if not A.no_crane_lidar:
    stops = [(-12.0, 0.0), (8.0, 0.0), (26.0, 0.0), (-28.0, 12.0)]       # home first, then along the hangar (last one off the tail fin line)
    done = 0
    for x, y in stops:
        T = pose([x, y, 17.9], roll_deg=180); Te = perturb(T, 0.002, 0.01, rng)   # pose from the crane's T-Mac via tracker
        if done and occ.state_at(np.array([[x, y, 17.9]]))[0] != 1:
            log(f"   crane lidar stop ({x:+.0f}, {y:+.0f}) NOT proven free yet -> skipped"); continue
        p, dbg = mob.capture(scene, T, dwell_s=5.0)                     # 5 s per stop: no gaps in the map near the cables
        occ.carve(Te[:3, 3], _to_world(Te, p), dbg["miss_dirs"] @ Te[:3, :3].T)
        w = foreground(p, Te, str(HANGAR), pose_sigma_m=0.002, pose_sigma_deg=0.01); inb = np.all((w > bmin - 0.5) & (w < bmax + 0.5), 1)
        fg_pts.append(w[inb]); fg_org.append(np.repeat(Te[:3, 3][None], inb.sum(), 0)); occ.add_occupied(w[inb]); done += 1
    s3 = occ.summary()
    log(f"3b. after crane-head lidar ({done} stops): free {s3['free']*100:.0f}% | unknown {s3['unknown']*100:.0f}% | occupied {s3['occupied']*100:.1f}%  ({time.time()-T0:.0f} s)")

# ---- 4. surface patches ----
P, Nrm = surface_patches(np.vstack(fg_pts), np.vstack(fg_org))
log(f"4. surface patches (0.3 m): {len(P):,}  ({time.time()-T0:.0f} s)")

# ---- 5. viewpoints ----
hangar = HangarMap(HANGAR)
cams, dirs, stand, n_noroom = candidates(P, Nrm, occ, hangar)
cov = coverage(cams, dirs, P, Nrm)
chosen, n_need, n_seen = greedy_cover(cov, len(P))
log(f"5. candidates {len(cams):,} (no free space in front: {n_noroom}) | greedy picks {len(chosen):,} views covering "
    f"{n_seen:,}/{len(P):,} patches ({n_seen/len(P)*100:.1f}%)  ({time.time()-T0:.0f} s)")
log(f"   standoffs used: " + ", ".join(f"{s:.1f} m x{np.sum(np.isclose(stand[chosen], s))}" for s in (1.8, 1.3, 1.0)) + f", underside (2.2 m camera height) x{np.sum(~np.isin(np.round(stand[chosen],2), [1.8,1.3,1.0]))}")

# ---- 6. robot assignment ----
pick = np.array(chosen)
if A.sample and A.sample < len(pick): pick = rng.choice(pick, A.sample, replace=False)
t6 = time.time(); res = assign(cams[pick], dirs[pick], occ, hangar)
names = np.array([r[0] or "none" for r in res])
# where each robot has to be for each view: floor robot base (x, y, yaw), crane frame (x, y, z)
robot_pose = np.array([[r[1].x, r[1].y, r[1].yaw if r[0] == "floor" else r[1].z] if r[1] is not None else [np.nan] * 3 for r in res])
log(f"6. assignment of {len(pick)} views ({time.time()-t6:.0f} s, {(time.time()-t6)/len(pick)*1000:.0f} ms/view): "
    f"floor {np.mean(names=='floor')*100:.0f}% | crane {np.mean(names=='crane')*100:.0f}% | UNREACHABLE {np.mean(names=='none')*100:.0f}%")
un = pick[names == "none"]
if len(un):
    zc = cams[un, 2]; dz = dirs[un, 2]
    log(f"   unreachable views: camera z min/median/max {zc.min():.1f}/{np.median(zc):.1f}/{zc.max():.1f} m | "
        f"looking up {np.mean(dz>0.5)*100:.0f}% | sideways {np.mean(np.abs(dz)<=0.5)*100:.0f}% | looking down {np.mean(dz<-0.5)*100:.0f}%")

# ---- 7. TEST ONLY: grade against the true surface ----
truth = scene.object.sample_points_uniformly(200_000); TP = np.asarray(truth.points)
tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
near = np.array([tree.search_knn_vector_3d(p, 1)[2][0] for p in TP]) ** 0.5
log(f"7. TEST: true surface within 0.4 m of a patch (= seen by some lidar): {np.mean(near < 0.4)*100:.1f}% of area")
miss = TP[near >= 0.4]
if len(miss):
    log(f"   not seen by any lidar yet: z median {np.median(miss[:,2]):.1f} m; below 3 m {np.mean(miss[:,2]<3)*100:.0f}%; "
        f"8 m+ {np.mean(miss[:,2]>8)*100:.0f}%  -> found during scanning from Zivid data (Step 9b re-planning)")
np.savez_compressed(OUT / "plan9a.npz", P=P, N=Nrm, cams=cams, dirs=dirs, stand=stand, chosen=np.array(chosen),
                    pick=pick, robot=names, robot_pose=robot_pose, miss=miss[::20], bmin=bmin, bmax=bmax, state=occ.state, lo=occ.lo, v=occ.v)
log(f"total {time.time()-T0:.0f} s"); (OUT / "report9a.txt").write_text("\n".join(lines)); print("saved", OUT)
