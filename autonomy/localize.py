"""Estimate a sensor's pose by matching its scan to the hangar map (ICP).

AUTONOMY SIDE: uses ONLY the hangar STL (allowed - it is the map we are given)
and the sensor's own measured points. Never the object STL, never the true pose.

ICP = Iterative Closest Point: repeatedly (1) pair each scan point with the
nearest map point, (2) find the small rotation+translation that best lines the
pairs up, (3) apply it, until it stops improving. Result: the sensor's pose.
"""
import numpy as np
import open3d as o3d                                  # provides ICP and point clouds

_MAP = {}                                             # cache so the hangar map is only built once


def hangar_map(hangar_stl, n=600_000):
    """Turn the hangar STL into a dense point cloud WITH surface normals (ICP's target)."""
    if hangar_stl not in _MAP:
        m = o3d.io.read_triangle_mesh(str(hangar_stl)); m.compute_triangle_normals()   # load the map + normals
        _MAP[hangar_stl] = m.sample_points_uniformly(n, use_triangle_normal=True)       # 600k evenly spread points
    return _MAP[hangar_stl]


def refine_pose_icp(points_local, T_init, hangar_stl, max_corr_m=0.25, iters=50):
    """Point-to-plane ICP of a scan (in the sensor frame) onto the hangar map.
    T_init  = prior estimate of the pose (e.g. installation survey, ~1-3 cm off).
    Returns (refined pose, fitness = fraction of points matched, inlier RMS error)."""
    src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points_local))  # the scan as a point cloud
    src = src.voxel_down_sample(0.05)                 # thin to one point per 5 cm cube: faster, evenly weighted
    tgt = hangar_map(hangar_stl)                      # what the scan should line up with
    res = o3d.pipelines.registration.registration_icp(
        src, tgt,
        max_corr_m,                                   # ignore pairs more than 25 cm apart (not the same surface)
        T_init,                                       # start from the prior estimate
        o3d.pipelines.registration.TransformationEstimationPointToPlane(   # minimise distance ALONG the surface normal:
            o3d.pipelines.registration.TukeyLoss(k=0.05)),                 #   converges faster/more accurately; Tukey loss
                                                                           #   ignores outliers (e.g. points on the object)
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=iters))   # stop after 50 iterations at most
    return res.transformation, res.fitness, res.inlier_rmse
