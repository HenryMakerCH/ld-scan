#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""房间坐标系配准（FPFH 失败时）：
   1) 各自天花板掀平到 z=0；2) 最大竖墙给方位角 → 候选旋转 = 差角 + k*90°（k=0..3）
   3) 每个候选上做 2D 平移网格搜索（3D NN<30mm 命中率）；4) 3D 点对面 ICP 精修
用法: python tmp_reg_room.py <dir> <trimYaw> <out.json>
"""
import json
import sys

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from analyze_cloud import ransac_planes
from level_cloud import rot_axis_angle
from merge_multi import cloud_from, apply_T, nn_stats

new_dir, trim, out_json = sys.argv[1], float(sys.argv[2]), sys.argv[3]

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = cloud_from(new_dir, trim, 20.0)
print("union %d | new %d" % (len(U), len(C)))


def level_and_wall(pts, tag):
    # 云台扫得不好的片（有洞/表面毛）tol=12 找不到水平面 → 逐步放宽到 20 / 30 mm
    horiz = []
    for tol in (12.0, 20.0, 30.0):
        pl = ransac_planes(pts, iters=400, tol=tol, max_planes=8)
        horiz = [(float(pts[m][:, 2].mean()), m.sum(), n, m) for n, d, m in pl if abs(n[2]) > 0.9]
        if horiz:
            break
    if not horiz:
        raise RuntimeError("[%s] 找不到水平面（天花板）" % tag)
    horiz.sort(key=lambda x: -x[0])
    _, cnt, n, mask = horiz[0]
    if n[2] < 0:
        n = -n
    ang = np.arccos(np.clip(n @ [0, 0, 1.0], -1, 1))
    axis = np.cross(n, [0, 0, 1.0])
    R = np.eye(3) if np.linalg.norm(axis) < 1e-9 else rot_axis_angle(axis, ang)
    p1 = pts @ R.T
    zc = float(np.median(p1[mask][:, 2]))
    L = np.eye(4); L[:3, :3] = R; L[:3, 3] = [0, 0, -zc]
    P = apply_T(pts, L)
    # 主墙：竖直面里点数最多
    walls = []
    for wtol in (12.0, 25.0):
        walls = [(m_.sum(), nn_, m_) for nn_, d_, m_ in ransac_planes(P, iters=300, tol=wtol, max_planes=8)
                 if abs(nn_[2]) < 0.2]
        if walls:
            break
    walls.sort(key=lambda x: -x[0])
    az = []
    for c_, n_, m_ in walls[:3]:
        az.append((float(np.degrees(np.arctan2(n_[1], n_[0]))) % 180.0, int(c_)))
    print("  [%s] level 倾角 %.2f° (天花板 %d 点) 竖墙方位 %s" % (tag, np.degrees(ang), cnt,
                                                     [(round(a, 2), c) for a, c in az]))
    return L, P, az


L_U, Ul, azU = level_and_wall(U, "union")
L_C, Cl, azC = level_and_wall(C, "new")

treeU = cKDTree(Ul)
rng = np.random.default_rng(0)
sub = Cl if len(Cl) <= 8000 else Cl[rng.choice(len(Cl), 8000, replace=False)]


def apply_xy(P, yaw_deg, tx, ty):
    a = np.radians(yaw_deg); c, s = np.cos(a), np.sin(a)
    Q = P.copy()
    Q[:, 0] = c * P[:, 0] - s * P[:, 1] + tx
    Q[:, 1] = s * P[:, 0] + c * P[:, 1] + ty
    return Q


def score(yaw_deg, tx, ty, tol=30.0):
    d = treeU.query(apply_xy(sub, yaw_deg, tx, ty), k=1, distance_upper_bound=tol)[0]
    return float(np.isfinite(d).mean())


base_yaw = azU[0][0] - azC[0][0]
best = None
for k in range(4):
    yaw = base_yaw + 90.0 * k
    for tx in np.arange(-1500, 1501, 150):
        for ty in np.arange(-1500, 1501, 150):
            s = score(yaw, tx, ty)
            if best is None or s > best[0]:
                best = (s, yaw, tx, ty)
    print("  k=%d yaw %.2f 候选完成，当前 best %.1f%% @ yaw %.2f (%.0f,%.0f)" %
          (k, yaw, 100 * best[0], best[1], best[2], best[3]), flush=True)

s0, yaw, tx, ty = best
# 局部精搜
for step_y, step_t in ((2.0, 60.0), (1.0, 30.0), (0.5, 10.0)):
    improved = True
    while improved:
        improved = False
        for dy in (-step_y, 0, step_y):
            for dx in (-step_t, 0, step_t):
                for dyy in (-step_t, 0, step_t):
                    c_ = (score(yaw + dy, tx + dx, ty + dyy), yaw + dy, tx + dx, ty + dyy)
                    if c_[0] > s0:
                        s0, yaw, tx, ty = c_
                        improved = True
print("2D best: %.1f%% @ yaw %.2f (%.0f, %.0f)" % (100 * s0, yaw, tx, ty))

# 3D 点对面 ICP 精修（在 leveled 坐标系里）
A4 = np.eye(4)
a_ = np.radians(yaw); c_, s_ = np.cos(a_), np.sin(a_)
A4[:3, :3] = [[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]]
A4[:3, 3] = [tx, ty, 0]
Ct = apply_T(Cl, A4)

pc_t = o3d.geometry.PointCloud(); pc_t.points = o3d.utility.Vector3dVector(Ul)
pc_t = pc_t.voxel_down_sample(15.0)
pc_t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=60, max_nn=30))
for dist in (40.0, 20.0, 12.0, 6.0):
    pc_s = o3d.geometry.PointCloud(); pc_s.points = o3d.utility.Vector3dVector(Ct)
    r = o3d.pipelines.registration.registration_icp(
        pc_s, pc_t, dist, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
    A4 = r.transformation @ A4
    Ct = apply_T(Cl, A4)
    print("  ICP %.0fmm: fitness %.3f rmse %.2f" % (dist, r.fitness, r.inlier_rmse))

T = np.linalg.inv(L_U) @ A4 @ L_C
Ct_base = apply_T(C, T)
s = nn_stats(Ct_base, U)
print("new→union: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
d = treeU.query(apply_T(C, T), k=1, distance_upper_bound=20.0)[0]
print("all-new 点 <20mm 占比: %.1f%%" % (100 * np.isfinite(d).mean()))
json.dump(T.tolist(), open(out_json, "w"), indent=1)
np.save("tmp_T_new_room.npy", T)
R = T[:3, :3]
print("T: yaw %.2f pitch %.2f roll %.2f 平移 (%.0f, %.0f, %.0f) mm → %s" % (
    np.degrees(np.arctan2(R[1, 0], R[0, 0])),
    np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3], out_json))
