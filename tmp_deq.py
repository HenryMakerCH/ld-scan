#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证：把 enc 量化台阶的 yaw 去量化（台阶内按序号线性插值），看体素/列均匀性是否改善"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz


def dequant_pass(yaw):
    """yaw: 单趟按到达顺序排列的 yaw 数组（enc 量化台阶）→ 台阶内线性插值"""
    y = yaw.copy()
    n = len(y)
    chg = np.flatnonzero(np.diff(y) != 0.0) + 1
    starts = np.r_[0, chg]
    ends = np.r_[chg, n]
    for j in range(len(starts) - 1):
        s0, s1 = int(starts[j]), int(ends[j])
        v0 = y[s0]
        v1 = y[int(starts[j + 1])]
        y[s0:s1] = v0 + (v1 - v0) * (np.arange(s1 - s0) + 0.5) / (s1 - s0)
    return y


run = "scans/run_20261224_185222"
yaw, a100, d, c, p, meta = load_npz([run])
y2 = yaw.copy()
for lab in np.unique(p):
    idx = np.flatnonzero(p == lab)
    y2[idx] = dequant_pass(yaw[idx])

for tag, y in (("enc 原始（台阶）", yaw), ("enc 去量化", y2)):
    m = (d > 20) & (d < 3500) & (np.abs(y) <= 90)
    yy = y[m]; aa = a100[m]; dd = d[m]; pp = p[m]
    ai = (aa // 50) % 720
    iy = np.floor((yy + 90) / 0.25).astype(int)
    ok = (iy >= 0) & (iy < 720)
    u = np.unique(iy[ok] * 720 + ai[ok])
    colcnt = np.bincount(u // 720, minlength=720)
    X, Y, Z = to_xyz(yy, aa / 100.0, dd)
    P = np.stack([X, Y, Z], 1)
    kk = np.floor(P / 8.0).astype(np.int64)
    key = kk[:, 0] * 4_000_000_000 + kk[:, 1] * 200_000 + kk[:, 2]
    nvox = np.unique(key).size
    print("%-18s n=%7d 覆盖 %5.1f%% 列内格 min/med %3d/%3d | 8mm 体素 %7d 样本/体素 %.2f"
          % (tag, m.sum(), 100 * u.size / (720 * 720), colcnt.min(), int(np.median(colcnt)),
             nvox, m.sum() / nvox))
