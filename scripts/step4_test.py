"""Step 4 check: do the sensor models produce sensible data?

1. One Mid-360 on the 12 m gallery (mounted upside down, looking down) scans
   the hangar + 787 for 1 s.
2. One Zivid 1.3 m below the fuselage looks up; one beside it looks sideways.
Saves world-frame PLYs to out/step4/ and checks Zivid noise against the true
surface (test-only: uses ground truth, like eval/).
"""
import sys, time
from pathlib import Path
import numpy as np
import open3d as o3d
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar, Zivid, _to_world
from sim.poses import pose, look_at

OUT = ROOT / "out" / "step4"; OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s): print(s); lines.append(s)

t0 = time.time()
scene = Scene(ROOT / "data/Hangar_model.stl", ROOT / "data/b787_10.stl")   # hangar + 787 in the raycasting engine
log(f"scene built in {time.time()-t0:.2f} s")

def save(name, pts):                              # write points to a PLY file you can open in a viewer
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    o3d.io.write_point_cloud(str(OUT / f"{name}.ply"), pc)

# --- 1. gallery lidar (upside down => looks -52..+7 deg) ---
lid = Lidar()                                     # Mid-360 model with the real specs
T = pose([0, -30.5, 12.6], yaw_deg=90, roll_deg=180)   # on the 12 m gallery, facing north, upside down
t0 = time.time(); p, dbg = lid.capture(scene, T, dwell_s=1.0)   # 1 s of scanning
w = _to_world(T, p); obj = scene.is_object(dbg["gid"])   # to world frame; which hits were on the 787 (test only)
log(f"lidar: {len(p):,} returns in {time.time()-t0:.2f} s; {obj.mean()*100:.1f}% on the 787 "
    f"({obj.sum():,} pts); range {np.linalg.norm(p,axis=1).min():.1f}-{np.linalg.norm(p,axis=1).max():.1f} m")
save("lidar_gallery", w)

# --- 2. Zivid views ---
# find the belly height under x=5,y=0 by casting a ray straight up from the floor
t_up, _, g = scene.cast(np.array([[5, 0, 0.1]]), np.array([[0, 0, 1.0]]))
belly = 0.1 + t_up[0]                             # height of the fuselage underside at that spot
log(f"787 belly above (5,0): z = {belly:.2f} m")
z = Zivid()                                       # Zivid 2+ MR130 model
views = {
    "zivid_below": look_at([5, 0, belly - 1.3], [5, 0, belly]),           # 1.3 m below the belly, looking up
    "zivid_side":  look_at([5, -4.5, belly + 1.5], [5, 0, belly + 1.5]),  # beside the fuselage, looking sideways
}
dist_scene = o3d.t.geometry.RaycastingScene()     # TEST ONLY: the true 787 surface, to measure point error
dist_scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(scene.object))
for name, T in views.items():
    t0 = time.time(); p, dbg = z.capture(scene, T)
    w = _to_world(T, p); obj = scene.is_object(dbg["gid"])
    if len(w):
        d = dist_scene.compute_distance(o3d.core.Tensor(w[obj].astype(np.float32))).numpy() * 1000   # each point's error vs truth (mm)
        log(f"{name}: {len(p):,} pts in {time.time()-t0:.2f} s ({z.nx}x{z.ny} rays); "
            f"on 787: {obj.mean()*100:.0f}%; error vs true surface: RMS {np.sqrt((d**2).mean()):.3f} mm, "
            f"max {d.max():.2f} mm, within 3 mm: {(d<3).mean()*100:.1f}%")
    else:
        log(f"{name}: 0 points (nothing in 0.8-2.7 m)")
    save(name, w)

(OUT / "report.txt").write_text("\n".join(lines))
print("saved", OUT / "report.txt")
