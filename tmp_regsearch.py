#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C(room_center_4) → A(run_slow10_2p) 全局配准参数搜索"""
import numpy as np
import open3d as o3d
from merge_test import cloud_from_dir
from merge3 import prep, apply_T


def try_reg(A, C, fv, md, seed, method):
    pa = prep(A, fv); pc = prep(C, fv)
    fa = o3d.pipelines.registration.compute_fpfh_feature(pa, o3d.geometry.KDTreeSearchParamHybrid(radius=fv * 4, max_nn=100))
    fc = o3d.pipelines.registration.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=fv * 4, max_nn=100))
    o3d.utility.random.seed(seed)
    if method == "fgr":
        res = o3d.pipelines.registration.registration_fgr_based_on_feature_matching(
            pc, pa, fc, fa,
            o3d.pipelines.registration.FastGlobalRegistrationOption(maximum_correspondence_distance=md))
        return res.fitness, res.inlier_rmse, res.transformation
    r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pc, pa, fc, fa, True, md,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(md)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(400000, 0.999))
    return r.fitness, r.inlier_rmse, r.transformation


A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)
best = (0, None, None)
for method, fv, md, seed in [("fgr", 40, 30, 0), ("fgr", 40, 50, 0), ("fgr", 60, 50, 0),
                             ("ransac", 40, 50, 1), ("ransac", 40, 50, 2), ("ransac", 30, 40, 3),
                             ("ransac", 60, 60, 4), ("ransac", 40, 30, 5)]:
    try:
        f, rmse, T = try_reg(A, C, fv, md, seed, method)
        print("%-6s fv=%2d md=%2d seed=%d: fitness %.3f rmse %.1f" % (method, fv, md, seed, f, rmse), flush=True)
        if f > best[0]: best = (f, method, T)
    except Exception as e:
        print("ERR", method, e)
print("best fitness", best[0], best[1])
if best[2] is not None:
    np.save("tmp_best_CtoA.npy", best[2])
