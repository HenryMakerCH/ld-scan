#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""看弱列附近的 yaw 分布（0.05° 细格）与 enc 台阶结构"""
import numpy as np
from refine import load_npz

run = "scans/run_20261224_193300"
y, a, d, c, p, meta = load_npz([run])
s = p == 1
yy = y[s]
for lo, hi in ((-90.5, -87.5), (50.5, 53.0)):
    m = (yy >= lo) & (yy < hi)
    iy = np.floor((yy[m] - lo) / 0.05).astype(int)
    cnt = np.bincount(iy, minlength=int((hi - lo) / 0.05))
    print("== yaw %.1f..%.1f  每 0.05° 样本数 (中位 %.0f):" % (lo, hi, np.median(cnt)))
    print("   ", cnt.tolist())
    print("   总样本 %d" % m.sum())
# 精扫大体：找出列样本 > 中位 1.4 倍的尖峰
iy = np.floor((yy + 90) / 0.25).astype(int)
ok = (iy >= 0) & (iy < 720)
cnt = np.bincount(iy[ok], minlength=720)
med = np.median(cnt)
hi = np.where(cnt > 1.4 * med)[0]
print("尖峰列 (>1.4x中位): %s" % [(round(-90 + i * 0.25, 2), int(cnt[i])) for i in hi][:20])
