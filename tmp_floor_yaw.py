#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检查地面高度随 yaw 的变化：看末端是否出现高度跳变"""
import sys
import numpy as np
from refine import load_npz
from scan_low import to_xyz

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_4"
yaw, a100, d, c, p, meta = load_npz([path])
m = (d > 20) & (d < 3500)
X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
P = np.stack([X, Y, Z], 1)
Yw = yaw[m]; PP = p[m]
print("z pct:", np.round(np.percentile(P[:, 2], [1, 5, 25, 50, 75, 95, 99]), 0))

# 找地面：z 直方图里靠下的大峰
h, edges = np.histogram(P[:, 2], bins=200, range=(-1500, 2500))
top = np.argsort(h)[::-1][:5]
print("z 直方图 top 峰:", [(round((edges[i] + edges[i + 1]) / 2), int(h[i])) for i in top])

# 假设地面峰在 z≈z0，取 |z-z0|<80 的点当地面，按 yaw 分箱看 z
z0 = (edges[top[0]] + edges[top[0] + 1]) / 2
for zc in [z0]:
    print("取 z0=%.0f 附近 ±80 mm 当候选面" % zc)
    fl = np.abs(P[:, 2] - zc) < 80
    print("候选点数", fl.sum())
    for lab in (0, 1):
        print("--- pass", lab)
        for y0 in range(-90, 90, 10):
            s = fl & (PP == lab) & (Yw >= y0) & (Yw < y0 + 10)
            if s.sum() > 50:
                yy = np.percentile(P[s, 2], [25, 50, 75])
                print("  yaw %+4d..%+4d n=%5d  z p25/50/75 = %.0f / %.0f / %.0f" % (y0, y0 + 10, s.sum(), *yy))
