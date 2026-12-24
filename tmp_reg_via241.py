#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""204827 → 202452（同姿态、编码器坐标系相同）用 ICP 直接配；再把 202452 的 T 复合上去评估 union"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from merge_multi import cloud_from, apply_T

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
tree_u = cKDTree(U)

A = cloud_from("scans/run_20261224_202452", 90, 20.0)   # 参考（已配准好）
B = cloud_from("scans/run_20261224_204827", 90, 20.0)   # 待配
T_A = np.array(json.load(open("scans/run_20261224_202452/to_rs.json")))

d0 = cKDTree(A).query(B, k=1)[0]
print("自身坐标系直接比: B→A <30mm %.1f%%  <100mm %.1f%%  p50 %.0f" %
      (100 * (d0 < 30).mean(), 100 * (d0 < 100).mean(), np.median(d0)))

pc_t = o3d.geometry.PointCloud(); pc_t.points = o3d.utility.Vector3dVector(A)
pc_t = pc_t.voxel_down_sample(15.0)
pc_t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=60, max_nn=30))
T = np.eye(4)
for dist in (300.0, 150.0, 80.0, 40.0, 20.0):
    pc_s = o3d.geometry.PointCloud(); pc_s.points = o3d.utility.Vector3dVector(apply_T(B, T))
    r = o3d.pipelines.registration.registration_icp(
        pc_s, pc_t, dist, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80))
    T = r.transformation @ T
    d = cKDTree(A).query(apply_T(B, T), k=1)[0]
    print("  ICP %.0fmm fitness %.3f → B→A <20mm %.1f%%" % (dist, r.fitness, 100 * (d < 20).mean()))

T_B = T_A @ T
C2 = apply_T(B, T_B)
d = tree_u.query(C2, k=1)[0]
print("204827→union: <20mm %.1f%%  <50mm %.1f%%  p50 %.1f" % (100 * (d < 20).mean(), 100 * (d < 50).mean(), np.median(d)))
json.dump(T_B.tolist(), open("scans/run_20261224_204827/to_rs.json", "w"), indent=1)
R = T_B[:3, :3]
print("T_B: yaw %.2f pitch %.2f roll %.2f t (%.0f, %.0f, %.0f)" % (
    np.degrees(np.arctan2(R[1, 0], R[0, 0])), np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T_B[:3, 3]))
