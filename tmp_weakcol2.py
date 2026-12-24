#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""看弱列是不是距离过滤造成的：不加 d 过滤再数一遍；以及各趟 yaw 端点"""
import numpy as np
from refine import load_npz

run = "scans/run_20261224_193300"
y, a, d, c, p, meta = load_npz([run])
for lab in (0, 1):
    s = p == lab
    yy = y[s]; dd = d[s]
    print("pass %d yaw %.2f..%.2f  |d| 中位 %.0f" % (lab, yy.min(), yy.max(), np.median(dd)))
    iy = np.floor((yy + 90) / 0.25).astype(int)
    ok = (iy >= 0) & (iy < 720)
    c_all = np.bincount(iy[ok], minlength=720)
    m = (dd > 20) & (dd < 3500)
    c_val = np.bincount(iy[m & ok], minlength=720)
    want = [int((-89.25 + 90) / 0.25), int((-89.0 + 90) / 0.25), int((51.75 + 90) / 0.25)]
    if lab == 1:
        for w in want:
            print("   yaw %+.2f: 全部样本 %d / 有效样本 %d" % (w * 0.25 - 90, c_all[w], c_val[w]))
    print("   列样本 全部 min/med %d/%d | 有效 min/med %d/%d" % (c_all.min(), int(np.median(c_all)), c_val.min(), int(np.median(c_val))))
