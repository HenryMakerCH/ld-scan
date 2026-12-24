#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""列样本统计 + 弱列位置（可传多个 run）"""
import sys

import numpy as np
from refine import load_npz

for run in sys.argv[1:]:
    y, a, d, c, p, meta = load_npz([run])
    print("==", run)
    for lab in (0, 1):
        s = p == lab
        yy = y[s]
        iy = np.floor((yy + 90) / 0.25).astype(int)
        ok = (iy >= 0) & (iy < 720)
        cnt = np.bincount(iy[ok], minlength=720)
        med = np.median(cnt)
        weak = np.where(cnt < 0.6 * med)[0]
        print("  pass %d 中位 %d 最小 %d 弱列 %d 个: %s" %
              (lab, med, cnt.min(), len(weak),
               [(round(-90 + i * 0.25, 2), int(cnt[i])) for i in weak][:16]))
