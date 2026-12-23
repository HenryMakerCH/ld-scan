#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""x=0 高差的来历：按仰角 bin 看地面残差，检查仰角 90/270 两侧是否台阶"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz

yaw, a100, d, c, p, meta = load_npz(["scans/room_center_4"])
m = (d > 20) & (d < 3500)
X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
E = a100[m] / 100.0
P = np.stack([X, Y, Z], 1)

fl = Z < -600
Q = P[fl]; QE = E[fl]
c0 = Q.mean(0); u, s, vt = np.linalg.svd(Q - c0, full_matrices=False); n = vt[2]
if n[2] < 0: n = -n
res = (Q - c0) @ n
print("floor pts %d  plane normal (%.4f %.4f %.4f) tilt %.2f°" % (len(Q), *n, np.degrees(np.arccos(n[2]))))
print("\n按仰角（a100/100）分箱的地面残差:")
for lo in range(0, 360, 15):
    s = (QE >= lo) & (QE < lo + 15)
    if s.sum() > 100:
        print("  elev %3d..%3d n=%5d  res med %+6.1f  p25 %+6.1f p75 %+6.1f" %
              (lo, lo + 15, s.sum(), np.median(res[s]), *np.percentile(res[s], [25, 75])))

# 看仰角 80..100 与 260..280 附近是否有过渡/台阶
print("\n细看仰角 70..110 与 250..290 (每 2°)")
for rng in [(70, 110), (250, 290)]:
    for lo in range(*rng, 4):
        s = (QE >= lo) & (QE < lo + 4)
        if s.sum() > 20:
            print("  elev %3d..%3d n=%5d res med %+6.1f" % (lo, lo + 4, s.sum(), np.median(res[s])))
