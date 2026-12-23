#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合并云 rs+rc：按 yaw 分箱看两片的「高度差」(Δz) 与距离差，定位接缝处的高度跳变"""
import json
import numpy as np
from scipy.spatial import cKDTree
from refine import load_npz
from scan_low import to_xyz

T = np.array(json.load(open("scans/room_center/merge_reg/reg_transform.json")))

def load(path):
    yaw, a100, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    return np.stack([X, Y, Z], 1), yaw[m]

A, yA = load("D:/hermes/ld-lidar/scans/run_slow10_2p")
B, yB = load("scans/room_center")
Bt = B @ T[:3, :3].T + T[:3, 3]
print("nA", len(A), "nB", len(B))

# 对 A 的点找 B 最近邻 (限 200mm)
d_all, idx = cKDTree(Bt).query(A, k=1, distance_upper_bound=200)
ok = np.isfinite(d_all)
dz = A[ok, 2] - Bt[idx[ok], 2]
d_ok = d_all[ok]; y = yA[ok]
print("总体: med |Δz| %.1f   p90 %.1f" % (np.median(np.abs(dz)), np.percentile(np.abs(dz), 90)))
for lo in range(-90, 90, 10):
    s = (y >= lo) & (y < lo + 10)
    if s.sum() > 500:
        print("rs yaw %+4d..%+4d n=%6d  nn med %5.1f  Δz med %+6.1f  |Δz| p90 %5.1f  nn<50mm %.0f%%" %
              (lo, lo + 10, s.sum(), np.median(d_ok[s]), np.median(dz[s]), np.percentile(np.abs(dz[s]), 90), 100 * (d_ok[s] < 50).mean()))
