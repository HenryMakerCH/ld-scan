#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""x=0 台阶的干净统计：floor 平面 + 残差直方图 左/右分开"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz

for path, zcut in [("scans/room_center_4", -600), ("scans/room_center", -400)]:
    yaw, a100, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)
    fl = Z < zcut
    Q = P[fl]
    # 迭代平面（|res|<25 内点）
    mm = np.ones(len(Q), bool)
    for tol in (100, 50, 25):
        c0 = Q[mm].mean(0); _, _, vt = np.linalg.svd(Q[mm] - c0, full_matrices=False); n = vt[2]
        if n[2] < 0: n = -n
        res = (Q - c0) @ n
        mm = np.abs(res) < tol
    print("==", path, "floor pts", len(Q), "inlier", mm.sum(), "tilt %.2f°" % np.degrees(np.arccos(n[2])))
    Qm = Q[mm]; rm = res[mm]
    L = Qm[:, 0] < 0; Rr = ~L
    print("   x<0 n=%5d  res med %+6.2f  p10 %+6.1f p90 %+6.1f" % (L.sum(), np.median(rm[L]), *np.percentile(rm[L], [10, 90])))
    print("   x>0 n=%5d  res med %+6.2f  p10 %+6.1f p90 %+6.1f" % (Rr.sum(), np.median(rm[Rr]), *np.percentile(rm[Rr], [10, 90])))
    for lo in range(-400, 401, 50):
        s = Qm[:, 0] >= lo
        s = s & (Qm[:, 0] < lo + 50)
        if s.sum() > 30:
            print("   x %+4d..%+4d n=%5d res med %+6.2f" % (lo, lo + 50, s.sum(), np.median(rm[s])))
