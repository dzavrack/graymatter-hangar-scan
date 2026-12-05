"""Scoring tool (DEV ONLY - never called by a run). Implements the Brief's rules:

- A ground-truth surface point is COVERED when a cloud point is within 3 mm of it.
- Cloud points more than 100 mm from the true surface are thrown out.
- Points between 3 and 100 mm don't cover anything but DO count in RMS error.
- Coverage is weighted by surface area (we sample the true surface uniformly by area).
Also reports coverage at 100 mm, because GMR's Results page uses that number.
Validated: on GMR's sample scan it gives 0.13% @ 3 mm and 10.83% @ 100 mm (GMR: 0.13% / 10.9%).

Usage:  python3 -m eval.score <cloud.ply> <object.stl> [--samples 2000000]
"""
import argparse, sys
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree                     # fast nearest-neighbour search


def score(cloud_pts, mesh, n_samples=2_000_000, seed=0):
    # 1) distance of every cloud point to the TRUE surface (for the 100 mm filter + RMS error)
    rc = o3d.t.geometry.RaycastingScene()
    rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    d_pts = rc.compute_distance(o3d.core.Tensor(cloud_pts.astype(np.float32))).numpy().astype(float)
    keep = d_pts <= 0.100                             # judges discard points > 100 mm from the surface
    accepted = cloud_pts[keep]
    rms_mm = float(np.sqrt(np.mean(d_pts[keep] ** 2)) * 1000) if keep.any() else float("nan")   # RMS of accepted points, in mm

    # 2) sample the true surface evenly BY AREA, and find each sample's nearest accepted cloud point
    o3d.utility.random.seed(seed)                     # same samples every time = comparable results
    samples = np.asarray(mesh.sample_points_uniformly(n_samples).points)   # 2 million points on the true surface
    if len(accepted) == 0:
        return dict(cov3=0.0, cov100=0.0, rms_mm=rms_mm, n_points=len(cloud_pts), n_accepted=0)
    tree = cKDTree(accepted)                          # spatial index of our points
    d_s, _ = tree.query(samples, k=1, distance_upper_bound=0.100, workers=-1)   # distance from each surface sample to our nearest point
    return dict(
        cov3=float(np.mean(d_s <= 0.003)),            # fraction of surface with one of our points within 3 mm (THE score)
        cov100=float(np.mean(d_s <= 0.100)),          # same within 100 mm (Results-page number)
        rms_mm=rms_mm,
        n_points=len(cloud_pts),
        n_accepted=int(keep.sum()),
        area_m2=float(mesh.get_surface_area()),
    )


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cloud"); ap.add_argument("object_stl")          # inputs: our PLY, the true object STL
    ap.add_argument("--samples", type=int, default=2_000_000)
    a = ap.parse_args(argv)
    pts = np.asarray(o3d.io.read_point_cloud(a.cloud).points)
    mesh = o3d.io.read_triangle_mesh(a.object_stl)
    r = score(pts, mesh, a.samples)
    print(f"points: {r['n_points']:,}  accepted (<=100 mm): {r['n_accepted']:,}")
    print(f"coverage within 3 mm  (Brief's score): {r['cov3']*100:.2f} %")
    print(f"coverage within 100 mm (Results page): {r['cov100']*100:.2f} %")
    print(f"RMS point error (accepted points):     {r['rms_mm']:.1f} mm")
    return r


if __name__ == "__main__":
    main()
