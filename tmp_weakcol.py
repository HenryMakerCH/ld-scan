#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""看这次扫描(绝对零度基准)精扫的弱列位置 + yaw 绝对坐标"""
import numpy as np
from refine import load_npz

run = "scans/run_20261224_193300"
y, a, d, c, p, meta = load_npz([run])
print("pass_info:", [{k: v for k, v in pi.items() if k in ("yaw_map", "enc0", "enc_sign")} for pi in meta[0]["pass_info"]])
m = (d > 20) & (d < 3500) & (np.abs(y) <= 90)
yy = y[m]; pp = p[m]
for lab in (0, 1):
    s = pp == lab
    iy = np.floor((yy[s] + 90) / 0.25).astype(int)
    cnt = np.bincount(iy, minlength=720)
    med = np.median(cnt)
    weak = np.where(cnt < 0.6 * med)[0]
    print("pass %d 中位 %d 最小 %d | 弱列: %s" %
          (lab, med, cnt.min(), [(round(-90 + i * 0.25, 2), int(cnt[i])) for i in weak][:12]))
    if lab == 1:
        # 精扫单趟覆盖（按格）
        ai = ((a[m][s] // 50) % 720).astype(int)
        u = np.unique(iy * 720 + ai)
        print("   精扫单趟覆盖 %.1f%%" % (100 * u.size / (720 * 720)))
