"""How many fixed lidars do we actually need? Compare layouts v1 (10), v2 (6), v3 (4).
For each layout:
  - visibility of the empty hangar at 0.3 m and 3 m (>=1 and >=2 lidars)
  - visibility of the floor AROUND the 787 (shadows: can we still see behind it?)
  - small-part detection: the 30 cm part at 8 random spots, 5 s dwell
Test-only (uses ground truth to grade)."""
import sys
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar
from sim.layout import fixed_lidar_poses
from sim.poses import rot_zyx
from autonomy.detect import detect_object
HANGAR = ROOT / "data/Hangar_model.stl"
OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)

def vis(scene, poses, G):
    cnt = np.zeros(len(G), int)
    for T in poses:
        v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
        el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))
        t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)
        cnt += (el >= -7) & (el <= 52) & (dist <= 40) & (t >= dist - 0.05)
    return cnt

xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])
empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
# floor points around/under the 787 that are not inside it: at 0.3 m height
G = grid(0.3)
rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
free = rc.compute_distance(o3d.core.Tensor(G.astype(np.float32))).numpy() > 0.5
small = o3d.io.read_triangle_mesh(str(ROOT / "data/test_objects/small_part_30cm.stl"))
rng = np.random.default_rng(7)
spots = rng.uniform([-35, -28], [35, 28], (8, 2))

log("layout | lidars | empty 0.3 m (>=1 / >=2) | empty 3 m (>=1 / >=2) | floor around 787 (>=1 / >=2) | 30 cm part: found, avg pts")
for lay in ("v1", "v2_6", "v3_4"):
    P = fixed_lidar_poses(lay); lid = Lidar(rng=np.random.default_rng(1))
    c0 = vis(empty, P, grid(0.3)); c3 = vis(empty, P, grid(3.0)); cp = vis(plane, P, G)[free]
    found, npts = 0, []
    for xy in spots:
        m = o3d.geometry.TriangleMesh(small); m.rotate(rot_zyx(rng.uniform(0, 360)), center=(0, 0, 0))
        b = m.get_axis_aligned_bounding_box(); m.translate([xy[0] - b.get_center()[0], xy[1] - b.get_center()[1], -b.min_bound[2]])
        f = OUT / "_small.stl"; m.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(f), m)
        sc = Scene(HANGAR, f)
        det = detect_object([(lid.capture(sc, T, dwell_s=5.0)[0], T) for T in P], str(HANGAR))
        ok = det is not None and np.linalg.norm((det['bmin'] + det['bmax'])[:2] / 2 - xy) < 1.0
        found += ok; npts.append(det['n_obj'] if ok else 0)
    log(f"{lay:6s} | {len(P):6d} | {np.mean(c0>=1)*100:5.1f}% / {np.mean(c0>=2)*100:5.1f}%       | "
        f"{np.mean(c3>=1)*100:5.1f}% / {np.mean(c3>=2)*100:5.1f}%   | {np.mean(cp>=1)*100:5.1f}% / {np.mean(cp>=2)*100:5.1f}%            | "
        f"{found}/8, {np.mean(npts):.0f} pts (min {min(npts)})")
(OUT / "compare.txt").write_text("\n".join(lines)); print("saved", OUT / "compare.txt")
