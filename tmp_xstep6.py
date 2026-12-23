#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""x=0 台阶是否与趟数/仰角支/距离有关"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz

yaw, a100, d, c, p, meta = load_npz(["scans/room_center_4"])
m = (d > 20) & (d < 3500)
X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
E = a100[m] / 100.0; PP = p[m]; Yw = yaw[m]; D = d[m]
sel = Z < -600
Q = np.stack([X[sel], Y[sel], Z[sel]], 1); Qe = E[sel]; Qp = PP[sel]; Qy = Yw[sel]; Qd = D[sel]
mm = np.ones(len(Q), bool)
for tol in (100, 50, 25):
    c0 = Q[mm].mean(0); _, _, vt = np.linalg.svd(Q[mm] - c0, full_matrices=False); n = vt[2]
    if n[2] < 0: n = -n
    res = (Q - c0) @ n
    mm = np.abs(res) < tol
print("inliers", mm.sum())
for lab in (0, 1):
    for side, sname in [(Q[:, 0] < 0, "x<0"), (Q[:, 0] > 0, "x>0")]:
        s = mm & (Qp == lab) & side
        print("pass%d %s n=%5d res med %+6.2f" % (lab, sname, s.sum(), np.median(res[s])))
print("\n按 elev 分箱（inlier）:")
for lo in range(0, 180, 10):
    s = mm & (Qe >= lo) & (Qe < lo + 10)
    if s.sum() > 50:
        print(" elev %3d..%3d n=%5d res med %+6.2f" % (lo, lo + 10, s.sum(), np.median(res[s])))
print("\n距离分箱:")
for lo in range(800, 3000, 200):
    s = mm & (Qd >= lo) & (Qd < lo + 200) & (Q[:, 0] > 0)
    s2 = mm & (Qd >= lo) & (Qd < lo + 200) & (Q[:, 0] < 0)
    if s.sum() > 50 and s2.sum() > 50:
        print(" d %4d..%4d : x>0 res %+6.2f (n=%4d) | x<0 res %+6.2f (n=%4d)" % (lo, lo + 200, np.median(res[s]), s.sum(), np.median(res[s2]), s2.sum()))
