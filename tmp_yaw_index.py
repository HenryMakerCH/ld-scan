#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证：把 yaw 从「到达时间线性映射」改成「样本序号线性映射」，看缺口/尖峰是否消失"""
import json
import sys

import numpy as np

from refine import load_npz

for path in sys.argv[1:]:
    yaw, a100, d, c, p, meta = load_npz([path])
    info = meta[0]["pass_info"] if meta else []
    mi = (d > 20) & (d < 3500)
    a = (a100 // 50) % 720
    print("==", path.split("/")[-1])
    for k, lab in enumerate(np.unique(p)):
        s = (p == lab) & mi
        n = int((p == lab).sum())
        yf = info[k]["yaw_from"] if k < len(info) else -91.0
        yt = info[k]["yaw_to"] if k < len(info) else 91.0
        # 当前（时间）映射
        y_old = yaw[s]
        # 序号映射：该趟第 i 个样本 → yf + (yt-yf)*(i+0.5)/N
        idx = np.flatnonzero(p == lab)[mi[p == lab]]
        idx = idx - np.flatnonzero(p == lab)[0]          # 趟内序号
        y_new = yf + (yt - yf) * (idx + 0.5) / n
        for tag, y in (("时间", y_old), ("序号", y_new)):
            iy = np.floor((y + 90) / 0.25).astype(int)
            ok = (iy >= 0) & (iy < 720)
            cnt = np.bincount(iy[ok], minlength=720)
            med = np.median(cnt)
            weak = (cnt < 0.6 * med).sum()
            spike = (cnt > 1.4 * med).sum()
            u = np.unique(iy[ok] * 720 + a[s][ok])
            print("  pass %d %s: n=%7d 覆盖 %5.1f%% 中位列样本 %4d 弱列 %2d 尖峰 %2d 最小列 %4d" %
                  (k, tag, s.sum(), 100 * u.size / (720 * 720), med, weak, spike, cnt.min()))
