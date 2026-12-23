#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""同位置交集检查：任意几个 run 两两 20mm 体素交集"""
import sys
import itertools
import numpy as np
from scipy.spatial import cKDTree
from refine import load_npz
from scan_low import to_xyz

runs = sys.argv[1:]
clouds = {}
for r in runs:
    yaw, a100, d, c, p, meta = load_npz([r])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)
    k = np.floor(P / 20.0).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    clouds[r] = P[idx]
    print("%-22s %6d pts" % (r, len(idx)))

for (a, A), (b, B) in itertools.combinations(clouds.items(), 2):
    ta = cKDTree(A)
    d_ab = ta.query(B, k=1, distance_upper_bound=20.0)[0]
    tb = cKDTree(B)
    d_ba = tb.query(A, k=1, distance_upper_bound=20.0)[0]
    print("%-22s vs %-22s  A⊂B %.1f%%  B⊂A %.1f%%" % (a, b, 100 * np.isfinite(d_ba).mean(), 100 * np.isfinite(d_ab).mean()))
