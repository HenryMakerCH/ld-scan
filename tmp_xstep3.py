#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检查各个 run 的 fine_voxel / raw 在 x=0 左右的地面/表面残差是否也有台阶"""
import sys
import numpy as np
import open3d as o3d

for f in sys.argv[1:]:
    P = np.asarray(o3d.io.read_point_cloud(f).points)
    z = P[:, 2]
    fl = z < np.percentile(z, 15)           # 最下面 15% 当“地面”
    Q = P[fl]
    c0 = Q.mean(0); _, _, vt = np.linalg.svd(Q - c0, full_matrices=False); n = vt[2]
    if n[2] < 0: n = -n
    res = (Q - c0) @ n
    print("== %s  n=%d floor=%d tilt=%.2f°" % (f, len(P), fl.sum(), np.degrees(np.arccos(n[2]))))
    left = Q[:, 0] < 0; right = ~left
    print("   x<0 res med %+6.1f (n=%d) | x>0 res med %+6.1f (n=%d)" % (np.median(res[left]), left.sum(), np.median(res[right]), right.sum()))
    for lo in (-400, -200, -100, -50, 0, 50, 100, 200, 400):
        s = (Q[:, 0] >= lo) & (Q[:, 0] < lo + 100 if lo < 0 or lo == 0 else Q[:, 0] < lo + 100)
        s = (Q[:, 0] >= lo) & (Q[:, 0] < lo + 100)
        if s.sum() > 30:
            print("     x %+5d..%+5d n=%5d res med %+6.1f" % (lo, lo + 100, s.sum(), np.median(res[s])))
