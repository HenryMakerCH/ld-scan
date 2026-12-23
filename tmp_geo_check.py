#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三个云的基本几何对比：z 范围、顶部平面、倾角"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz

for path in ["D:/hermes/ld-lidar/scans/run_slow10_2p", "scans/room_center", "scans/room_center_2", "scans/room_center_4"]:
    yaw, a100, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)
    z = P[:, 2]
    print("==", path, "n=%d" % len(P))
    print("   z p1 %.0f p50 %.0f p99 %.0f max %.0f | x p1 %.0f p99 %.0f | y p1 %.0f p99 %.0f" %
          (np.percentile(z, 1), np.percentile(z, 50), np.percentile(z, 99), z.max(),
           np.percentile(P[:, 0], 1), np.percentile(P[:, 0], 99), np.percentile(P[:, 1], 1), np.percentile(P[:, 1], 99)))
    # 顶部平面（z 最高 12%）
    sel = z > np.percentile(z, 88)
    Q = P[sel]
    mask = np.ones(len(Q), bool)
    for tol in (200, 100, 50, 25):
        c0 = Q[mask].mean(0); u, s, vt = np.linalg.svd(Q[mask] - c0, full_matrices=False); n = vt[2]
        if n[2] < 0: n = -n
        mask = np.abs((Q - c0) @ n) < tol
    print("   顶面 inlier %d normal (%.4f %.4f %.4f) tilt %.2f° z0 %.0f" %
          (mask.sum(), *n, np.degrees(np.arccos(n[2])), c0[2]))
