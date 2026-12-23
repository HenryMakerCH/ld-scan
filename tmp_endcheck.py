#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rs+rc 合并后，按 yaw 分箱看哪里的两片不一致（检查末端偏移）"""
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

treeB = cKDTree(Bt); treeA = cKDTree(A)
dA = treeB.query(A, k=1, distance_upper_bound=100)[0]
dB = treeA.query(Bt, k=1, distance_upper_bound=100)[0]
print("rs→rc: 20mm内 %.1f%% ; rc→rs: 20mm内 %.1f%%" % (100 * (dA < 20).mean(), 100 * (dB < 20).mean()))
for lo in range(-90, 90, 15):
    s = (yA >= lo) & (yA < lo + 15) & np.isfinite(dA)
    if s.sum() > 500:
        print("rs yaw %4d..%4d: n=%5d med nn %5.1f p75 %5.1f <20mm %.1f%%" %
              (lo, lo + 15, s.sum(), np.median(dA[s]), np.percentile(dA[s], 75), 100 * (dA[s] < 20).mean()))
for lo in range(-90, 90, 15):
    s = (yB >= lo) & (yB < lo + 15) & np.isfinite(dB)
    if s.sum() > 500:
        print("rc yaw %4d..%4d: n=%5d med nn %5.1f p75 %5.1f <20mm %.1f%%" %
              (lo, lo + 15, s.sum(), np.median(dB[s]), np.percentile(dB[s], 75), 100 * (dB[s] < 20).mean()))
