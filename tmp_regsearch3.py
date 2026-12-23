#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对候选种子精修：RANSAC(同种子复现) → ICP → 评分（p50、<20mm占比），选出最优 T_C→A"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from merge_test import cloud_from_dir
from merge3 import prep, apply_T

A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)
pa = prep(A, 40.0); pc = prep(C, 40.0)
fa = o3d.pipelines.registration.compute_fpfh_feature(pa, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
fc = o3d.pipelines.registration.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
treeA = cKDTree(A)
treeC = cKDTree(C)


def icp_refine(T, dists=(50.0, 20.0, 12.0)):
    for d in dists:
        pb = o3d.geometry.PointCloud(); pb.points = o3d.utility.Vector3dVector(C)
        pb.transform(T)
        rb = o3d.pipelines.registration.registration_icp(
            pb, pa, d, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        T = rb.transformation @ T
    return T


seeds = [10, 25, 11, 22, 15, 1, 9, 6, 21, 39, 27, 13, 8, 14, 24, 37]
res = []
for seed in seeds:
    o3d.utility.random.seed(seed)
    r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pc, pa, fc, fa, True, 50.0,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(50.0)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(200000, 0.999))
    T = icp_refine(r.transformation)
    Ct = apply_T(C, T)
    d_ac = treeA.query(Ct, k=1, distance_upper_bound=400)[0]
    d_ac = d_ac[np.isfinite(d_ac)]
    p50 = np.median(d_ac); lt20 = (d_ac < 20).mean()
    # 反向：A 点到 C' 的距离
    d_ca = treeC.query(apply_T(A, np.linalg.inv(T)), k=1, distance_upper_bound=400)[0]
    d_ca = d_ca[np.isfinite(d_ca)]
    lt20b = (d_ca < 20).mean()
    res.append((float(lt20), float(lt20b), float(p50), seed, T))
    print("seed %2d: ICP后 C→A <20mm %.1f%%  p50 %.1f  | A→C' <20mm %.1f%%" % (seed, 100 * lt20, p50, 100 * lt20b), flush=True)

res.sort(key=lambda x: -(x[0] + x[1]))
best = res[0]
print("best seed", best[3], "lt20 %.3f/%.3f p50 %.1f" % best[:3])
np.save("tmp_best_CtoA.npy", best[4])
json.dump({"seed": best[3], "p50": best[2], "lt20": best[0], "lt20b": best[1]}, open("tmp_best_CtoA.json", "w"))
