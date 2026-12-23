#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校验/局部搜索新扫场配准：在给定 T 附近做 (yaw, tx, ty) 网格搜索，看 3D <20mm 占比能不能更高"""
import json
import sys
import numpy as np
from scipy.spatial import cKDTree

from merge_multi import cloud_from, apply_T

new_dir = sys.argv[1]; trim = float(sys.argv[2]); Tjson = sys.argv[3]
tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = cloud_from(new_dir, trim, 20.0)
T0 = np.array(json.load(open(Tjson)))
treeU = cKDTree(U)
rng = np.random.default_rng(0)
Cs = C if len(C) <= 25000 else C[rng.choice(len(C), 25000, replace=False)]


def score(T, tol=20.0):
    d = treeU.query(apply_T(Cs, T), k=1, distance_upper_bound=tol)[0]
    return float(np.isfinite(d).mean())


def perturb(T, dyaw, dx, dy):
    a = np.radians(dyaw); c, s = np.cos(a), np.sin(a)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    D = np.eye(4); D[:3, :3] = Rz; D[:3, 3] = [dx, dy, 0]
    # 绕 C 的质心旋转更合理，但平移量小，直接左乘也够用
    return D @ T


print("T0 得分 <20mm: %.1f%%" % (100 * score(T0)))
best = (score(T0), 0, 0, 0)
for dyaw in np.arange(-12, 12.1, 2.0):
    for dx in (-400, -200, 0, 200, 400):
        for dy in (-400, -200, 0, 200, 400):
            s = score(perturb(T0, dyaw, dx, dy))
            if s > best[0]:
                best = (s, dyaw, dx, dy)
print("粗搜 best: %.1f%% @ dyaw %+.1f dx %+.0f dy %+.0f" % (100 * best[0], best[1], best[2], best[3]))
s2, dyaw, dx, dy = best
for it in range(3):
    step_y, step_t = 1.0, 100.0
    improved = True
    while improved:
        improved = False
        for ddy in (-step_y, 0, step_y):
            for ddx in (-step_t, 0, step_t):
                for ddy2 in (-step_t, 0, step_t):
                    cand = (score(perturb(T0, dyaw + ddy, dx + ddx, dy + ddy2)), dyaw + ddy, dx + ddx, dy + ddy2)
                    if cand[0] > s2:
                        s2, dyaw, dx, dy = cand; improved = True
    step_y /= 2; step_t /= 2
print("精搜 best: %.1f%% @ dyaw %+.2f dx %+.0f dy %+.0f" % (100 * s2, dyaw, dx, dy))
T1 = perturb(T0, dyaw, dx, dy)
np.save("tmp_T_new_fine.npy", T1)
print("写出 tmp_T_new_fine.npy")
