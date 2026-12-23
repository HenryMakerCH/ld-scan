#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C(room_center_4) → A(run_slow10_2p) 配准：多随机种子 RANSAC + 重力方向约束筛选"""
import json
import numpy as np
import open3d as o3d
from merge_test import cloud_from_dir
from merge3 import prep, apply_T
from scipy.spatial import cKDTree

A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)

# A 的「上」法向：来自 level_cloud 的 R
RA = np.array(json.load(open("D:/hermes/ld-lidar/scans/run_slow10_2p/leveled/level_transform.json"))["R"])
nA = RA[2, :]            # R @ n_up = z  →  n_up = R.T @ z = R[2,:]
print("nA:", np.round(nA, 4))

# C 的上法向：对 z 最高的 5% 做双次 SVD 平面拟合
def top_normal(P, frac=0.95):
    Q = P[P[:, 2] > np.percentile(P[:, 2], frac * 100)]
    m = np.ones(len(Q), bool)
    for tol in (200, 100, 50, 25):
        c0 = Q[m].mean(0); u, s, vt = np.linalg.svd(Q[m] - c0, full_matrices=False); n = vt[2]
        if n[2] < 0: n = -n
        m = np.abs((Q - c0) @ n) < tol
    return n

for fr in (0.90, 0.95):
    nC = top_normal(C, fr)
    print("nC(frac %.2f): %s tilt %.2f°" % (fr, np.round(nC, 4), np.degrees(np.arccos(nC[2]))))
nC = top_normal(C, 0.95)

pa = prep(A, 40.0); pc = prep(C, 40.0)
fa = o3d.pipelines.registration.compute_fpfh_feature(pa, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
fc = o3d.pipelines.registration.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=160, max_nn=100))
treeA = cKDTree(A)
cands = []
for seed in range(1, 41):
    o3d.utility.random.seed(seed)
    r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pc, pa, fc, fa, True, 50.0,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(50.0)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(200000, 0.999))
    T = r.transformation
    gerr = np.degrees(np.arccos(np.clip((T[:3, :3] @ nC) @ nA, -1, 1)))
    ct = apply_T(C[:4000], T)
    dd, _ = treeA.query(ct, k=1, distance_upper_bound=100)
    ov = np.isfinite(dd).mean()
    cands.append((r.fitness, seed, gerr, ov))
    print("seed %2d fit %.3f rmse %.1f gerr %.1f° ov20<100 %.2f" % (seed, r.fitness, r.inlier_rmse, gerr, ov), flush=True)
np.save("tmp_cands.npy", np.array([[c[0], c[1], c[2], c[3]] for c in cands]))
ok = [c for c in cands if c[2] < 4.0]
print("重力约束通过的候选:", len(ok))
