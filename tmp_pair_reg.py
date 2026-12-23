#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两两配准可行性格：4 个 run 所有 pair 试 FPFH+RANSAC+ICP，报最佳 p50/<20mm"""
import itertools
import sys
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from merge3 import prep, apply_T
from merge_test import cloud_from_dir

runs = {
    "rs": "D:/hermes/ld-lidar/scans/run_slow10_2p",
    "rc": "scans/room_center",
    "rc2": "scans/room_center_2",
    "rc4": "scans/room_center_4",
}
names = sys.argv[1:] if len(sys.argv) > 1 else list(runs)
cl = {k: cloud_from_dir(v, 20.0) for k, v in runs.items() if k in names}


def reg_pair(A, C, seeds=(1, 2, 3)):
    pa = prep(A, 40.0); pc = prep(C, 40.0)
    fa = o3d.pipelines.registration.compute_fpfh_feature(pa, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
    fc = o3d.pipelines.registration.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
    treeA = cKDTree(A)
    best = None
    for sd in seeds:
        o3d.utility.random.seed(sd)
        r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            pc, pa, fc, fa, True, 50.0,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
            [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
             o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(50.0)],
            o3d.pipelines.registration.RANSACConvergenceCriteria(200000, 0.999))
        T = r.transformation
        for d in (50.0, 20.0, 12.0):
            pb = o3d.geometry.PointCloud(); pb.points = o3d.utility.Vector3dVector(C); pb.transform(T)
            rb = o3d.pipelines.registration.registration_icp(
                pb, pa, d, np.eye(4),
                o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
            T = rb.transformation @ T
        Ct = apply_T(C, T)
        dd = treeA.query(Ct, k=1, distance_upper_bound=500)[0]; dd = dd[np.isfinite(dd)]
        lt20 = float((dd < 20).mean()); p50 = float(np.median(dd))
        if best is None or lt20 > best[0]:
            best = (lt20, p50, sd, T)
    return best


for a, b in itertools.combinations(cl, 2):
    lt, p50, sd, T = reg_pair(cl[a], cl[b])
    print("%-4s → %-4s  best(seed %d): <20mm %.1f%%  p50 %.1f mm" % (a, b, sd, 100 * lt, p50), flush=True)
    np.save("tmp_pair_%s_%s.npy" % (a, b), T)
