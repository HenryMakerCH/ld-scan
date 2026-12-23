#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C(room_center_4) → A(run_slow10_2p)：校平后做 yaw+平移 4DoF 精修"""
import json
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from merge_test import cloud_from_dir
from merge3 import apply_T


def rot_axis_angle(axis, ang):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    c, s = np.cos(ang), np.sin(ang); x, y, z = a
    return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                     [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                     [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])


def top_plane(P, frac=0.95):
    Q = P[P[:, 2] > np.percentile(P[:, 2], frac * 100)]
    m = np.ones(len(Q), bool)
    for tol in (200, 100, 50, 25):
        c0 = Q[m].mean(0); u, s, vt = np.linalg.svd(Q[m] - c0, full_matrices=False); n = vt[2]
        if n[2] < 0: n = -n
        m = np.abs((Q - c0) @ n) < tol
    return n, float(c0 @ n)


def level_T(P, frac=0.95):
    """返回 4x4：P_lv = P @ R.T + t（天花面 → z=0 平面）"""
    n, d = top_plane(P, frac)
    ang = np.arccos(np.clip(n[2], -1, 1))
    ax = np.cross(n, [0, 0, 1.0])
    R = np.eye(3) if np.linalg.norm(ax) < 1e-9 else rot_axis_angle(ax, ang)
    t = np.array([0, 0, -d]) - R @ np.array([0, 0, 0])
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = [0, 0, -d]  # 只做旋转 + z 平移
    return M


A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)
LA = level_T(A); LC = level_T(C)
Al = apply_T(A, LA); Cl = apply_T(C, LC)
print("leveled: A z range %.0f..%.0f ; C z range %.0f..%.0f" % (Al[:, 2].min(), Al[:, 2].max(), Cl[:, 2].min(), Cl[:, 2].max()))
treeA = cKDTree(Al)

T0 = np.load("tmp_best_CtoA.npy")
Tlv = LA @ T0 @ np.linalg.inv(LC)
print("Tlv 的 R 应接近 z 轴旋转：\n", np.round(Tlv[:3, :3], 3))
theta0 = np.degrees(np.arctan2(Tlv[1, 0], Tlv[0, 0]))
print("初始 yaw %.1f  t=(%.0f, %.0f, %.0f)" % (theta0, *Tlv[:3, 3]))


def cost(p):
    th, tx, ty = p
    a = np.radians(th); c, s = np.cos(a), np.sin(a)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    Q = Cl @ R.T + [tx, ty, 0]
    d = treeA.query(Q, k=1, distance_upper_bound=120)[0]
    d = d[np.isfinite(d)]
    # 截断均值（对漏配稳健）
    return float(np.mean(np.minimum(d, 80.0)))


p0 = np.array([theta0, Tlv[0, 3], Tlv[1, 3]])
print("初始 cost %.1f" % cost(p0))
res = minimize(cost, p0, method="Nelder-Mead", options=dict(xatol=1e-3, fatol=1e-3, maxiter=400))
th, tx, ty = res.x
print("精修后 yaw %.2f  t=(%.0f, %.0f)  cost %.1f" % (th, tx, ty, res.fun))
a = np.radians(th); c, s = np.cos(a), np.sin(a)
Topt = np.eye(4); Topt[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; Topt[:3, 3] = [tx, ty, 0]
T_final = np.linalg.inv(LA) @ Topt @ LC
Ct = apply_T(C, T_final)
d = treeA.query(Ct, k=1, distance_upper_bound=300)[0]; d = d[np.isfinite(d)]
print("最终 C→A: p50 %.1f mm  <20mm %.1f%%  <10mm %.1f%%  (n=%d)" % (np.median(d), 100 * (d < 20).mean(), 100 * (d < 10).mean(), (d < 20).sum()))
np.save("tmp_best_CtoA_leveled.npy", T_final)
json.dump({"yaw": float(th), "tx": float(tx), "ty": float(ty), "cost": float(res.fun)}, open("tmp_best_CtoA_leveled.json", "w"))
