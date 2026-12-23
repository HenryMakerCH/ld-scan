#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 merge_multi 结果基础上，用 rs+rc1 合并云当目标对 rc5 做更细的 ICP 精修，并评估平面/重叠一致性"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from merge_multi import cloud_from, apply_T, load_run
from analyze_cloud import ransac_planes
from scan_low import to_xyz

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
T_rc = np.array(tj["adds"][0]["T"])
T_rc5 = np.array(tj["adds"][1]["T"])
A = cloud_from(tj["base"], None, 20.0)
B = apply_T(cloud_from(tj["adds"][0]["dir"], None, 20.0), T_rc)
C = cloud_from(tj["adds"][1]["dir"], 90.0, 20.0)

# 目标 = rs + rc1
Tgt = np.vstack([A, B])
pc_t = o3d.geometry.PointCloud(); pc_t.points = o3d.utility.Vector3dVector(Tgt)
pc_t = pc_t.voxel_down_sample(15.0)
pc_t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=60, max_nn=30))
print("target", len(pc_t.points))


def stats(P, label):
    for nm, R in (("rs", A), ("rc1", B)):
        d = cKDTree(R).query(P, k=1, distance_upper_bound=300)[0]
        d = d[np.isfinite(d)]
        print("  %-6s → %-4s 命中 %.1f%% p25 %.1f p50 %.1f p75 %.1f" %
              (label, nm, 100 * len(d) / len(P), *np.percentile(d, [25, 50, 75])))


stats(apply_T(C, T_rc5), "rc5旧")

T = T_rc5.copy()
for dist in (20.0, 10.0, 6.0):
    pc_s = o3d.geometry.PointCloud(); pc_s.points = o3d.utility.Vector3dVector(C)
    pc_s.transform(T)
    r = o3d.pipelines.registration.registration_icp(
        pc_s, pc_t, dist, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80))
    T = r.transformation @ T
    print("ICP %.0fmm: fitness %.3f rmse %.2f" % (dist, r.fitness, r.inlier_rmse))
Ct = apply_T(C, T)
stats(Ct, "rc5新")
R = T[:3, :3]
print("变换: 旋转 %.2f° yaw %.2f pitch %.2f roll %.2f 平移 (%.0f, %.0f, %.0f) mm" %
      (np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))),
       np.degrees(np.arctan2(R[1, 0], R[0, 0])),
       np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
       np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3]))
dR = T[:3, :3] @ T_rc5[:3, :3].T
print("相对旧变换增量: 旋转 %.2f° 平移 %.1f mm" %
      (np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))),
       np.linalg.norm(T[:3, 3] - T_rc5[:3, 3])))
np.save("tmp_T_rc5_refined.npy", T)


def planes(P, nm):
    print("\n--- %s 平面" % nm)
    out = {}
    for n, dd, mask in sorted(ransac_planes(P, iters=400, tol=12.0, max_planes=8), key=lambda x: -x[2].sum())[:6]:
        if n[2] < 0:
            n, dd = -n, -dd
        kind = "水平" if abs(n[2]) > 0.9 else ("竖直" if abs(n[2]) < 0.2 else "斜")
        print("  %s n=%6d 法向 (%+.4f,%+.4f,%+.4f) 偏距 %+8.1f 方位 %+7.2f" %
              (kind, mask.sum(), n[0], n[1], n[2], dd,
               np.degrees(np.arctan2(n[1], n[0])) if kind == "竖直" else 0))
        if kind == "水平" and "ceil" not in out:
            out["ceil"] = (n, dd)
    return out


pA = planes(A, "rs"); pB = planes(B, "rc1"); pC = planes(Ct, "rc5新")
for k in ("ceil",):
    for nm, PP in (("rc1", pB), ("rc5新", pC)):
        if k in pA and k in PP:
            n1, d1 = pA[k]; n2, d2 = PP[k]
            print("%s vs rs %s: 法向夹角 %.2f° 偏距差 %+.1f mm" %
                  (nm, k, np.degrees(np.arccos(np.clip(n1 @ n2, -1, 1))), d2 - d1))
