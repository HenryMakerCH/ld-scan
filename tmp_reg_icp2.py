#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 202452 的变换当初始值，ICP 精修 204827 → union；打真实命中率"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from merge_multi import cloud_from, apply_T, nn_stats

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = cloud_from("scans/run_20261224_204827", 90, 20.0)
T = np.array(json.load(open("scans/run_20261224_202452/to_rs.json")))
tree = cKDTree(U)


def report(tag, T):
    C2 = apply_T(C, T)
    d, _ = tree.query(C2, k=1)
    st = nn_stats(C2, U)
    print("%s: real<20 %.1f%%  <50 %.1f%%  p50(cond) %.1f  n_in200 %d/%d  z %.0f..%.0f" %
          (tag, 100 * (d < 20).mean(), 100 * (d < 50).mean(), st["p50"], st["n"], len(C), C2[:, 2].min(), C2[:, 2].max()))


report("T from 202452", T)

pc_t = o3d.geometry.PointCloud(); pc_t.points = o3d.utility.Vector3dVector(U)
pc_t = pc_t.voxel_down_sample(15.0)
pc_t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=60, max_nn=30))
src0 = apply_T(C, T)
for dist in (300.0, 150.0, 80.0, 40.0, 20.0):
    pc_s = o3d.geometry.PointCloud(); pc_s.points = o3d.utility.Vector3dVector(apply_T(C, T))
    r = o3d.pipelines.registration.registration_icp(
        pc_s, pc_t, dist, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80))
    T = r.transformation @ T
    print("  ICP %.0fmm fitness %.3f rmse %.2f" % (dist, r.fitness, r.inlier_rmse))
    report("   after %.0f" % dist, T)

json.dump(T.tolist(), open("scans/run_20261224_204827/to_rs_icp.json", "w"), indent=1)
R = T[:3, :3]
print("T: yaw %.2f pitch %.2f roll %.2f t (%.0f, %.0f, %.0f)" % (
    np.degrees(np.arctan2(R[1, 0], R[0, 0])), np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3]))
