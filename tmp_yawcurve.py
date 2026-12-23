#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""理论检查：同一 run 两趟之间「残余 yaw 偏移」随 yaw 的曲线 δ(yaw)。
方法：每个 yaw 小窗内，把 pass2 点云绕 z 轴微转 δ，使它与 pass1 的最近邻距离最小 → δ*(yaw)。
如果末端偏移是「yaw 角度误差」，δ*(yaw) 会在 ±90 附近变大或突变。"""
import sys
import numpy as np
from scipy.spatial import cKDTree
from refine import load_npz
from scan_low import to_xyz

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center/raw.npz"
yaw, a100, d, c, p, meta = load_npz([path])
m = (d > 20) & (d < 3500)
X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
P = np.stack([X, Y, Z], 1)
Yw = yaw[m]; PP = p[m]
print("file:", path, "n:", len(P))

print("yaw0   δ*(°)   代价(mm)  n1/n2")
for y0 in range(-87, 88, 6):
    w = 4.0
    s1 = (PP == 0) & (np.abs(Yw - y0) < w)
    s2 = (PP == 1) & (np.abs(Yw - y0) < w)
    if s1.sum() < 200 or s2.sum() < 200:
        continue
    A1 = P[s1]; B2 = P[s2]
    # 缩一点：每 3 个取 1
    A1 = A1[::3]; B2 = B2[::3]
    best = (1e9, 0.0)
    for dg in np.arange(-1.5, 1.51, 0.05):
        a = np.radians(dg); c_, s_ = np.cos(a), np.sin(a)
        R = np.array([[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]])
        Q = B2 @ R.T
        t = cKDTree(Q)
        dd = t.query(A1, k=1, distance_upper_bound=200)[0]
        dd = dd[np.isfinite(dd)]
        if len(dd) < 50: continue
        cost = float(np.median(dd))
        if cost < best[0]:
            best = (cost, dg)
    print("%+5.0f   %+6.2f   %6.1f   %d/%d" % (y0, best[1], best[0], s1.sum(), s2.sum()))
