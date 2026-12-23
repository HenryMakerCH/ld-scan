#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对最优 T_C→A 做精修与校验（平面一致性 / ICP 多尺度）"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from merge_test import cloud_from_dir
from merge3 import apply_T

A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)
T = np.load("tmp_best_CtoA.npy")
pa = o3d.geometry.PointCloud(); pa.points = o3d.utility.Vector3dVector(A)
pa.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=80, max_nn=30))
treeA = cKDTree(A); treeC = cKDTree(C)

# 平面一致性：C 的顶面（top 5% 拟合） vs A 的“顶面”
def top_plane(P, frac):
    Q = P[P[:, 2] > np.percentile(P[:, 2], frac * 100)]
    m = np.ones(len(Q), bool)
    for tol in (200, 100, 50, 25):
        c0 = Q[m].mean(0); u, s, vt = np.linalg.svd(Q[m] - c0, full_matrices=False); n = vt[2]
        if n[2] < 0: n = -n
        m = np.abs((Q - c0) @ n) < tol
    return n, c0 @ n

nC, dC = top_plane(C, 0.95)
nA, dA = top_plane(A, 0.95)
nC2 = T[:3, :3] @ nC
cC = T[:3, :3] @ (nC * dC) + T[:3, 3]
print("C 顶面 → A 后法向差 %.2f°；平面：A d=%.0f, C d=%.0f mm" % (np.degrees(np.arccos(np.clip(nA @ nC2, -1, 1))), dA, cC @ nA))
print("A 顶面 tilt %.2f° ; C 顶面 tilt %.2f°" % (np.degrees(np.arccos(nA[2])), np.degrees(np.arccos(nC[2]))))

# ICP 多尺度
for dists in [(50, 20, 12, 8), (30, 15, 8, 5)]:
    T2 = T.copy()
    for d in dists:
        pb = o3d.geometry.PointCloud(); pb.points = o3d.utility.Vector3dVector(C); pb.transform(T2)
        rb = o3d.pipelines.registration.registration_icp(
            pb, pa, d, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=100))
        T2 = rb.transformation @ T2
        print("dist %.0f fitness %.3f rmse %.1f" % (d, rb.fitness, rb.inlier_rmse))
    Ct = apply_T(C, T2)
    d_ac = treeA.query(Ct, k=1, distance_upper_bound=500)[0]; d_ac = d_ac[np.isfinite(d_ac)]
    print("最终 C→A: p50 %.1f <20mm %.1f%% <10mm %.1f%% | n<20 %d" % (np.median(d_ac), 100 * (d_ac < 20).mean(), 100 * (d_ac < 10).mean(), (d_ac < 20).sum()))
    np.save("tmp_best_CtoA_v2.npy", T2)
