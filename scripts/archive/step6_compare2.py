"""Round 2: (a) find out why the 30 cm part was missed, (b) test the CRANE SWEEP idea.
Layouts: v1 (10 fixed) vs sweep+corners (1 crane lidar sweeping + 4 low corner lidars).
Pass criteria ("thorough"):
  1. empty hangar 100% seen by >=1 sensor at 0.3 m and 3 m
  2. >=95% of floor around the 787 seen by >=1
  3. 30 cm part found 8/8 with >=10 points"""
import sys, time
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from sim.scene import Scene
from sim.sensors import Lidar
from sim.layout import fixed_lidar_poses, crane_sweep_poses
from sim.poses import rot_zyx, perturb
from autonomy.detect import detect_object
from autonomy.localize import refine_pose_icp
HANGAR = ROOT / "data/Hangar_model.stl"; OUT = ROOT / "out/step6"; lines = []
def log(s=""): print(s); lines.append(s)

def vis_one(scene, T, G):
    v = G - T[:3, 3]; dist = np.linalg.norm(v, axis=1); u = v / dist[:, None]
    el = np.degrees(np.arcsin(np.clip((u @ T[:3, :3])[:, 2], -1, 1)))
    t, _, _ = scene.cast(np.repeat(T[:3, 3][None], len(G), 0), u)
    return (el >= -7) & (el <= 52) & (dist <= 40) & (t >= dist - 0.05)

def vis(scene, sensors, G):
    """sensors: list of lists of poses (a moving sensor = many poses; counts once)."""
    cnt = np.zeros(len(G), int)
    for poses in sensors:
        seen = np.zeros(len(G), bool)
        for T in poses: seen |= vis_one(scene, T, G)
        cnt += seen
    return cnt

xs, ys = np.arange(-38, 39, 2.0), np.arange(-34, 35, 2.0)
grid = lambda z: np.array([[x, y, z] for y in ys for x in xs])
empty = Scene(HANGAR); plane = Scene(HANGAR, ROOT / "data/b787_10.stl")
pm = o3d.io.read_triangle_mesh(str(ROOT / "data/b787_10.stl"))
G = grid(0.3); rc = o3d.t.geometry.RaycastingScene(); rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(pm))
free = rc.compute_distance(o3d.core.Tensor(G.astype(np.float32))).numpy() > 0.5
small = o3d.io.read_triangle_mesh(str(ROOT / "data/test_objects/small_part_30cm.stl"))
rng = np.random.default_rng(7); spots = rng.uniform([-35, -28], [35, 28], (8, 2))
ts, sweep = crane_sweep_poses()
_, sA = crane_sweep_poses(y=-12.0); _, sB = crane_sweep_poses(y=12.0, x0=38.0, x1=-38.0)
sweep2 = sA + sB                      # two passes, out along y=-12, back along y=+12
layouts = {
    "v1 (10 fixed)": dict(fixed=fixed_lidar_poses("v1"), sweep=None),
    "v4 (8 fixed)": dict(fixed=fixed_lidar_poses("v4_8"), sweep=None),
    "sweep + 4 corners (5)": dict(fixed=fixed_lidar_poses("corners4"), sweep=sweep),
    "2-pass sweep + 4 corners (5)": dict(fixed=fixed_lidar_poses("corners4"), sweep=sweep2),
}
# --- how well does scan-to-map ICP locate the MOVING crane lidar? (encoder prior 2 cm / 0.05 deg)
lidv = Lidar(rng=np.random.default_rng(3)); epos, eang = [], []
for T in sweep[::25]:
    p, _ = lidv.capture(empty, T, dwell_s=0.5)
    T1, fit, _ = refine_pose_icp(p, perturb(T, 0.02, 0.05, rng), str(HANGAR))
    epos.append(np.linalg.norm(T1[:3, 3] - T[:3, 3]))
    eang.append(np.degrees(np.arccos(np.clip((np.trace(T1[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))))
SW_POS = float(np.sqrt(np.mean(np.square(epos)))); SW_ANG = float(np.sqrt(np.mean(np.square(eang))))
log(f"moving crane lidar, encoder prior (20 mm, 0.05 deg) -> ICP to hangar map: RMS {SW_POS*1000:.1f} mm, {SW_ANG:.4f} deg ({len(epos)} checks)")
log(f"crane sweep: 1 pass = {len(sweep)} poses, {ts[-1]:.0f} s at 0.5 m/s (assumed crane speed); 2-pass = ~{2*ts[-1]:.0f} s\n")
for name, L in layouts.items():
    sensors = [[T] for T in L["fixed"]] + ([L["sweep"][::8]] if L["sweep"] else [])
    c0 = vis(empty, sensors, grid(0.3)); c3 = vis(empty, sensors, grid(3.0)); cp = vis(plane, sensors, G)[free]
    log(f"== {name}")
    log(f"   1) empty 0.3 m: >=1 {np.mean(c0>=1)*100:.1f}%  >=2 {np.mean(c0>=2)*100:.1f}% | 3 m: >=1 {np.mean(c3>=1)*100:.1f}%  >=2 {np.mean(c3>=2)*100:.1f}%")
    log(f"   2) floor around 787: >=1 {np.mean(cp>=1)*100:.1f}%  >=2 {np.mean(cp>=2)*100:.1f}%")
    lid = Lidar(rng=np.random.default_rng(1)); found = 0
    for k, xy in enumerate(spots):
        m = o3d.geometry.TriangleMesh(small); m.rotate(rot_zyx(rng.uniform(0, 360)), center=(0, 0, 0))
        b = m.get_axis_aligned_bounding_box(); m.translate([xy[0] - b.get_center()[0], xy[1] - b.get_center()[1], -b.min_bound[2]])
        f = OUT / "_small.stl"; m.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(f), m)
        sc = Scene(HANGAR, f)
        scans, on_part = [], 0
        for T in L["fixed"]:
            p, dbg = lid.capture(sc, T, dwell_s=5.0)
            scans.append((p, perturb(T, 0.0015, 0.002, rng), 0.002, 0.002))   # fixed: post-ICP accuracy (Step 6 B)
            on_part += sc.is_object(dbg["gid"]).sum()
        if L["sweep"]:
            for T in L["sweep"]:                              # 0.5 s of data at each step
                p, dbg = lid.capture(sc, T, dwell_s=0.5)
                # moving pose: crane encoders + scan-to-map ICP each 0.5 s (accuracy measured below)
                scans.append((p, perturb(T, SW_POS, SW_ANG, rng), SW_POS, SW_ANG))
                on_part += sc.is_object(dbg["gid"]).sum()
        det = detect_object(scans, str(HANGAR))
        if det is None:
            log(f"   3) spot {k} ({xy[0]:6.1f},{xy[1]:6.1f}): raw hits on part {on_part:4d} -> NOT FOUND (no cluster)"); continue
        c = (det['bmin'] + det['bmax']) / 2; ok = np.linalg.norm(c[:2] - xy) < 1.0
        found += ok and det['n_obj'] >= 10
        log(f"   3) spot {k} ({xy[0]:6.1f},{xy[1]:6.1f}): raw hits on part {on_part:4d} -> biggest cluster "
            f"{det['n_obj']} pts at ({c[0]:.1f},{c[1]:.1f},{c[2]:.1f}), {det['n_clusters']} clusters, fg pts {det['n_fg']} -> {'OK' if ok else 'WRONG CLUSTER'}")
    log(f"   3) small part found with >=10 pts: {found}/8\n")
(OUT / "compare2.txt").write_text("\n".join(lines)); print("saved", OUT / "compare2.txt")
