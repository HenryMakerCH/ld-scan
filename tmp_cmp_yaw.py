#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对比 index-yaw 与 enc-yaw 两次扫描的 yaw 分布/唯一值/步长"""
import numpy as np
from refine import load_npz

for path in ["scans/run_20261224_123014", "scans/run_20261224_185222"]:
    y, a, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500) & (np.abs(y) <= 90)
    yy = y[m]; pp = p[m]
    print("==", path.split("/")[-1], "n=%d" % m.sum(),
          "yaw_map", [pi.get("yaw_map") for pi in meta[0]["pass_info"]])
    for lab in (0, 1):
        s = pp == lab
        iy = np.floor((yy[s] + 90) / 0.25).astype(int)
        cnt = np.bincount(iy, minlength=720)
        u = np.unique(yy[s])
        dy = np.diff(u)
        print("   pass %d 空列 %d 列样本 min/med/max %d/%d/%d | 唯一yaw %d 中位步长 %.4f° 最大步长 %.3f° | yaw %.2f..%.2f"
              % (lab, int((cnt == 0).sum()), int(cnt.min()), int(np.median(cnt)), int(cnt.max()),
                 len(u), np.median(dy), dy.max(), yy[s].min(), yy[s].max()))
