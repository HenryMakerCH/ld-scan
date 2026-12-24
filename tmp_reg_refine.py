#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 v3 粗解附近细修：yaw ±8° / 平移 ±900，再定点 ICP；输出最终 T"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from level_cloud import rot_axis_angle
from merge_multi import cloud_from, apply_T

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = cloud_from("scans/run_20261224_204827", 90, 20.0)
A = apply_T(cloud_from("scans/run_20261224_202452", 90, 20.0), np.array(json.load(open("scans/run_20261224_202452/to_rs.json"))))


def ransac_horiz(pts, tol=20.0, iters=1500, seed=0):
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(pts), size=(iters, 3))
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
        cnt = int((np.abs(pts @ nn + d) < tol).sum())
        if cnt > best[0]:
            best = (cnt, (nn, d))
    nn, d = best[1]
    m = np.abs(pts @ nn + d) < tol
    q = pts[m] - pts[m].mean(0)
    _, _, vt = np.linalg.svd(q[::max(1, len(q) // 20000)], full_matrices=False)
    nn = vt[-1]
    if nn[2] < 0:
        nn = -nn
    d = -nn @ pts[m].mean(0)
    return nn, float(d)


def level(pts):
    z = pts[:, 2]
    nn, d = ransac_horiz(pts[z > np.percentile(z, 92)])
    mask = np.abs(pts @ nn + d) < 20.0
    ang = np.arccos(np.clip(nn @ [0, 0, 1.0], -1, 1))
    axis = np.cross(nn, [0, 0, 1.0])
    R = np.eye(3) if np.linalg.norm(axis) < 1e-9 else rot_axis_angle(axis, ang)
    p1 = pts @ R.T
    zc = float(np.median(p1[mask][:, 2]))
    L = np.eye(4); L[:3, :3] = R; L[:3, 3] = [0, 0, -zc]
    return L, apply_T(pts, L)


L_U, Ul = level(U)
L_C, Cl = level(C)
treeU = cKDTree(Ul)
sub = Cl if len(Cl) <= 6000 else Cl[np.random.default_rng(0).choice(len(Cl), 6000, replace=False)]


def ap(P, yaw, tx, ty):
    a = np.radians(yaw); c, s = np.cos(a), np.sin(a)
    Q = P.copy()
    Q[:, 0] = c * P[:, 0] - s * P[:, 1] + tx
    Q[:, 1] = s * P[:, 0] + c * P[:, 1] + ty
    return Q


def sc(yaw, tx, ty, tol):
    d = treeU.query(ap(sub, yaw, tx, ty), k=1, distance_upper_bound=tol)[0]
    return float(np.isfinite(d).mean())


best = (0.0, 79.22, -484.0, -2701.0)
for yaw in np.arange(79.22 - 8, 79.22 + 8.01, 2.0):
    for tx in np.arange(-484 - 900, -484 + 901, 150):
        for ty in np.arange(-2701 - 900, -2701 + 901, 150):
            s = sc(yaw, tx, ty, 60.0)
            if s > best[0]:
                best = (s, yaw, tx, ty)
print("wide: %.1f%% @ yaw %.1f (%.0f,%.0f)" % (100 * best[0], best[1], best[2], best[3]), flush=True)
s0, yaw, tx, ty = best
for tol, sy, st in ((50.0, 1.0, 60.0), (40.0, 0.4, 25.0), (30.0, 0.2, 10.0)):
    for _ in range(40):
        c_ = max((sc(yaw + dy, tx + dx, ty + dyy, tol), yaw + dy, tx + dx, ty + dyy)
                 for dy in (-sy, 0, sy) for dx in (-st, 0, st) for dyy in (-st, 0, st))
        if c_[0] > s0 + 1e-6:
            s0, yaw, tx, ty = c_
        else:
            break
    print("  refine tol %.0f: %.1f%% @ yaw %.2f (%.0f,%.0f)" % (tol, 100 * s0, yaw, tx, ty), flush=True)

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
    print("  ICP %.0fmm fitness %.3f rmse %.2f" % (dist, r.fitness, r.inlier_rmse), flush=True)

T = np.linalg.inv(L_U) @ A4 @ L_C
Ct = apply_T(C, T)
d = cKDTree(U).query(Ct, k=1)[0]
print("new→union: <20mm %.1f%%  <50mm %.1f%%  p50 %.1f" % (100 * (d < 20).mean(), 100 * (d < 50).mean(), np.median(d)))
da = cKDTree(A).query(Ct, k=1)[0]
print("new→202452: <20mm %.1f%%  <50mm %.1f%%" % (100 * (da < 20).mean(), 100 * (da < 50).mean()))
np.save("tmp/T_204827.npy", T)
R = T[:3, :3]
print("T: yaw %.2f pitch %.2f roll %.2f t (%.0f, %.0f, %.0f)" % (
    np.degrees(np.arctan2(R[1, 0], R[0, 0])), np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3]))
