#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两趟一致性 / 重影检查"""
import sys
import numpy as np

z = np.load(sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_2/raw.npz")
yaw = z["yaw"].astype(float); a100 = z["a100"].astype(np.int64); d = z["d"].astype(float); p = z["p"]
m = (d > 20) & (d < 3500)
y = yaw[m]; a = a100[m] // 50 % 720; dd = d[m]; pp = p[m]
iy = np.floor((y + 90) / 0.5).astype(int)
ok = (iy >= 0) & (iy < 360)
k = iy[ok] * 720 + a[ok]; w = dd[ok]; ps = pp[ok]

d0 = {}; d1 = {}
for kk, v, qq in zip(k, w, ps):
    (d0 if qq == 0 else d1)[kk] = v
common = set(d0) & set(d1)
print("common cells", len(common))
if common:
    diff = np.array([d0[c] - d1[c] for c in common])
    print("pass1-pass2 diff: n=%d med %.1f mean %.1f std %.1f | p10 %.1f p90 %.1f p99 %.1f" %
          (len(diff), np.median(diff), diff.mean(), diff.std(), *np.percentile(diff, [10, 90, 99])))
    print("|diff|>20mm %.1f%%" % (100 * (np.abs(diff) > 20).mean()))

# 按 yaw 分 bin 看两趟差是否随 yaw 变化（重影常是 yaw 映射偏了）
import collections
bins = collections.defaultdict(list)
d0_yaw = {}
for kk, v, qq, yy in zip(k, w, ps, y[ok]):
    pass
diff_yaw = []
for c in common:
    iy_c = c // 720
    diff_yaw.append((iy_c * 0.5 - 90, d0[c] - d1[c]))
dy = np.array(diff_yaw)
if len(dy):
    for lo in range(-90, 90, 30):
        sel = (dy[:, 0] >= lo) & (dy[:, 0] < lo + 30)
        if sel.sum():
            print("yaw %4d..%4d n=%5d med %+6.1f std %5.1f" % (lo, lo + 30, sel.sum(), np.median(dy[sel, 1]), dy[sel, 1].std()))
