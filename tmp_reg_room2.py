#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""房间坐标系配准 v2（robust 版）：顶部 10% 点用 RANSAC 找天花板水平面来掀平，
不依赖 ransac_planes 的随机输出；其余同 tmp_reg_room.py（4×90° 候选 → 2D 网格 → 3D ICP）。
用法: python tmp_reg_room2.py <dir> <trimYaw> <out.json>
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


def ransac_horiz(pts, tol=20.0, iters=1500, seed=0):
    """在 pts 上找水平面（|nz|>0.95），返回 (n, d, mask)"""
    rng = np.random.default_rng(seed)
    n = len(pts)
    idx = rng.integers(0, n, size=(iters, 3))
    best = (-1, None)
    for a, b, c in idx:
        p0, p1, p2 = pts[a], pts[b], pts[c]
        nn = np.cross(p1 - p0, p2 - p0)
        ln = np.linalg.norm(nn)
        if ln < 1e-9:
            continue
        nn = nn / ln
        if abs(nn[2]) < 0.95:
            continue
        d = -nn @ p0
        m = np.abs(pts @ nn + d) < tol
        cnt = int(m.sum())
        if cnt > best[0]:
            best = (cnt, (nn, d))
    cnt, (nn, d) = best
    m = np.abs(pts @ nn + d) < tol
    # SVD 精修
    q = pts[m] - pts[m].mean(0)
    _, _, vt = np.linalg.svd(q[::max(1, len(q) // 20000)], full_matrices=False)
    nn = vt[-1]
    if nn[2] < 0:
        nn = -nn
    d = -nn @ pts[m].mean(0)
    m = np.abs(pts @ nn + d) < tol
    return nn, float(d), m


def level(pts, tag):
    z = pts[:, 2]
    top = pts[z > np.percentile(z, 92)]
    nn, d, m = ransac_horiz(top)
    # 用全点集再取一次 inlier mask
    mask = np.abs(pts @ nn + d) < 20.0
    ang = np.arccos(np.clip(nn @ [0, 0, 1.0], -1, 1))
    axis = np.cross(nn, [0, 0, 1.0])
    R = np.eye(3) if np.linalg.norm(axis) < 1e-9 else rot_axis_angle(axis, ang)
    p1 = pts @ R.T
    zc = float(np.median(p1[mask][:, 2]))
    L = np.eye(4); L[:3, :3] = R; L[:3, 3] = [0, 0, -zc]
    P = apply_T(pts, L)
    # 主墙
    walls = []
    for wtol in (12.0, 25.0, 40.0):
        walls = [(mm.sum(), nn2, mm) for nn2, dd, mm in ransac_planes(P, iters=400, tol=wtol, max_planes=8)
                 if abs(nn2[2]) < 0.2]
        if walls:
            break
    walls.sort(key=lambda x: -x[0])
    az = [(float(np.degrees(np.arctan2(n2[1], n2[0]))) % 180.0, int(c_)) for c_, n2, _ in walls[:3]]
    print("  [%s] 天花板 n=(%.3f,%.3f,%.3f) 倾角 %.2f° 内点 %d | 竖墙方位 %s" %
          (tag, nn[0], nn[1], nn[2], np.degrees(ang), int(mask.sum()), [(round(a, 2), c) for a, c in az]), flush=True)
    return L, P, az


L_U, Ul, azU = level(U, "union")
L_C, Cl, azC = level(C, "new")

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
    print("  k=%d yaw %.2f → best %.1f%% @ yaw %.2f (%.0f,%.0f)" % (k, yaw, 100 * best[0], best[1], best[2], best[3]), flush=True)

s0, yaw, tx, ty = best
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
print("2D best: %.1f%% @ yaw %.2f (%.0f, %.0f)" % (100 * s0, yaw, tx, ty), flush=True)

A4 = np.eye(4)
a_ = np.radians(yaw); c_, s_ = np.cos(a_), np.sin(a_)
A4[:3, :3] = [[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]]
A4[:3, 3] = [tx, ty, 0]

pc_t = o3d.geometry.PointCloud(); pc_t.points = o3d.utility.Vector3dVector(Ul)
pc_t = pc_t.voxel_down_sample(15.0)
pc_t.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=60, max_nn=30))
for dist in (40.0, 20.0, 12.0, 6.0):
    pc_s = o3d.geometry.PointCloud(); pc_s.points = o3d.utility.Vector3dVector(apply_T(Cl, A4))
    r = o3d.pipelines.registration.registration_icp(
        pc_s, pc_t, dist, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
    A4 = r.transformation @ A4
    print("  ICP %.0fmm: fitness %.3f rmse %.2f" % (dist, r.fitness, r.inlier_rmse), flush=True)

T = np.linalg.inv(L_U) @ A4 @ L_C
# 真实命中率（全点，非条件）
tree_u = cKDTree(U)
d = tree_u.query(apply_T(C, T), k=1)[0]
print("new→union: <20mm %.1f%%  <50mm %.1f%%  p50 %.1f  (n=%d)" %
      (100 * (d < 20).mean(), 100 * (d < 50).mean(), np.median(d), len(d)))
json.dump(T.tolist(), open(out_json, "w"), indent=1)
R = T[:3, :3]
print("T: yaw %.2f pitch %.2f roll %.2f 平移 (%.0f, %.0f, %.0f) mm → %s" % (
    np.degrees(np.arctan2(R[1, 0], R[0, 0])), np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3], out_json))
