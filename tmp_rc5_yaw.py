#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rc5 与 rc4/rc 是否同位置（只是零位转动）：纯 yaw 搜索 20mm 体素交集"""
import sys
import numpy as np
from scipy.spatial import cKDTree
from merge_test import cloud_from_dir

A = cloud_from_dir(sys.argv[1], 20.0)   # 目标
B = cloud_from_dir(sys.argv[2], 20.0)   # 待旋转
print("nA", len(A), "nB", len(B), flush=True)
rng = np.random.default_rng(0)
if len(B) > 40000:
    B = B[rng.choice(len(B), 40000, replace=False)]
treeA = cKDTree(A)

def score(deg):
    t = np.radians(deg); c, s = np.cos(t), np.sin(t)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    d = treeA.query(B @ R.T, k=1, distance_upper_bound=20.0)[0]
    return float(np.isfinite(d).mean())

best = max(((score(a), a) for a in range(-180, 180, 3)))
print("粗搜 best yaw %+.1f° overlap %.1f%%" % (best[1], 100 * best[0]), flush=True)
fine = max(((score(best[1] + a * 0.25), best[1] + a * 0.25) for a in range(-12, 13)))
print("细搜 best yaw %+.2f° overlap %.1f%%" % (fine[1], 100 * fine[0]))
