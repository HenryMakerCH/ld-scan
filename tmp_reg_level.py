#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用「天花板平面掀平 + 墙 2D 配准」把新扫场配准到 rs 基准（FPFH 失败时用）：
   L_C(新) / L_U(已合并的 rs+rc1+rc5) → 各自把天花板法向摆到 +Z、天花板 z=0
   → 2D（xy）粗搜 yaw + 2D ICP 精修 → T = L_U^-1 · A · L_C → 存 json
用法: python tmp_reg_level.py scans/run_20261223_221018 90 scans/merge4_rs_rc1_rc5_run221018/run221018_to_rs.json
"""
import json
import sys

import numpy as np
from scipy.spatial import cKDTree

from analyze_cloud import ransac_planes
from level_cloud import rot_axis_angle
from merge_multi import cloud_from, apply_T, nn_stats

new_dir = sys.argv[1]
trim = float(sys.argv[2])
out_json = sys.argv[3]

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = cloud_from(new_dir, trim, 20.0)
print("union %d pts | new %d pts" % (len(U), len(C)))


def level(pts):
    """天花板(最大 |nz|>0.9 平面) → 旋转到 +Z、平移使天花板 z=0。返回 (L 4x4, 倾角，天花板点数)"""
    pl = ransac_planes(pts, iters=400, tol=12.0, max_planes=8)
    # 天花板 = 水平面里 z 最高的那个（不能用点数最多：地面点数可能更多）
    cand = [(float(pts[m][:, 2].mean()), m.sum(), n, m) for n, d, m in pl if abs(n[2]) > 0.9]
    cand.sort(key=lambda x: -x[0])
    zc0, cnt, n, mask = cand[0]
    if n[2] < 0:
        n = -n
    ang = np.arccos(np.clip(n @ [0, 0, 1.0], -1, 1))
    axis = np.cross(n, [0, 0, 1.0])
    R = np.eye(3) if np.linalg.norm(axis) < 1e-9 else rot_axis_angle(axis, ang)
    p1 = pts @ R.T
    zc = float(np.median(p1[mask][:, 2]))
    L = np.eye(4)
    L[:3, :3] = R
    L[:3, 3] = [0.0, 0.0, -zc]
    return L, float(np.degrees(ang)), int(cnt)


L_U, tilt_U, n_U = level(U)
L_C, tilt_C, n_C = level(C)
print("level U: 天花板 %d 点 倾角 %.2f° | level C: %d 点 倾角 %.2f°" % (n_U, tilt_U, n_C, tilt_C))

Ul = apply_T(U, L_U)
Cl = apply_T(C, L_C)


def wall_xy(P, lo=-1600.0, hi=-250.0):
    s = P[(P[:, 2] > lo) & (P[:, 2] < hi)]
    return s[:, :2]


Uxy = wall_xy(Ul)
Cxy = wall_xy(Cl)
print("墙切片 2D 点: U %d  C %d" % (len(Uxy), len(Cxy)))
rng = np.random.default_rng(0)
Ci = Cxy if len(Cxy) <= 30000 else Cxy[rng.choice(len(Cxy), 30000, replace=False)]
treeU = cKDTree(Uxy)


def rot2(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def score2(theta_deg, tol=60.0):
    d = treeU.query(Ci @ rot2(np.radians(theta_deg)).T, k=1, distance_upper_bound=tol)[0]
    return float(np.isfinite(d).mean())


best = max((score2(a), a) for a in range(0, 360, 3))
print("粗搜 yaw %d° → 60mm 内 %.1f%%" % (best[1], 100 * best[0]))
fine = max((score2(best[1] + a * 0.5), best[1] + a * 0.5) for a in range(-6, 7))
theta = fine[1]
print("细搜 yaw %.1f° → 60mm 内 %.1f%%" % (theta, 100 * fine[0]))

# 2D ICP（yaw + tx ty）
R2 = rot2(np.radians(theta))
t2 = np.zeros(2)
for it in range(40):
    Q = Ci @ R2.T + t2
    d, idx = treeU.query(Q, k=1, distance_upper_bound=120.0)
    ok = np.isfinite(d)
    if ok.sum() < 200:
        break
    A = Ci[ok]
    B = Uxy[idx[ok]]
    ma, mb = A.mean(0), B.mean(0)
    H = (A - ma).T @ (B - mb)
    U_, S_, Vt = np.linalg.svd(H)
    R = (Vt.T @ U_.T)
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U_.T
    t = mb - R @ ma
    R2, t2 = R, t
d, _ = treeU.query(Ci @ R2.T + t2, k=1, distance_upper_bound=200.0)
print("2D ICP 后: 命中 %.1f%%  中位 %.1f mm  yaw %.2f°  t (%.0f, %.0f) mm" %
      (100 * np.isfinite(d).mean(), np.nanmedian(d[np.isfinite(d)]),
       np.degrees(np.arctan2(R2[1, 0], R2[0, 0])), *t2))

A4 = np.eye(4)
A4[:2, :2] = R2
A4[:2, 3] = t2
T = np.linalg.inv(L_U) @ A4 @ L_C
print("\nT(new→rs):")
print(np.round(T, 4))
Ct = apply_T(C, T)
s = nn_stats(Ct, U)
print("校验 new→union: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
s = nn_stats(U, Ct)
print("校验 union→new: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
R = T[:3, :3]
print("旋转 %.1f° (yaw %.1f pitch %.1f roll %.1f) 平移 (%.0f, %.0f, %.0f) mm" % (
    np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))),
    np.degrees(np.arctan2(R[1, 0], R[0, 0])),
    np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))),
    np.degrees(np.arctan2(R[2, 1], R[2, 2])), *T[:3, 3]))
json.dump(T.tolist(), open(out_json, "w"), indent=1)
print("写出", out_json)
