#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""per-pass voxel 计数：看两次扫描各趟自身的体素数（判断是否 pass 间错位）"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz


def vox(X, Y, Z, vs=8.0):
    kk = np.stack([np.floor(X / vs), np.floor(Y / vs), np.floor(Z / vs)], 1).astype(np.int64)
    key = kk[:, 0] * 4_000_000_000 + kk[:, 1] * 200_000 + kk[:, 2]
    return np.unique(key).size


for run in ("scans/run_20261224_201128", "scans/run_20261224_202452"):
    y, a, d, c, p, meta = load_npz([run])
    m = (d > 20) & (d < 3500) & (np.abs(y) <= 90)
    print("==", run.split("/")[-1])
    for lab in (0, 1):
        s = m & (p == lab)
        X, Y, Z = to_xyz(y[s], a[s] / 100.0, d[s])
        print("   pass%d  n=%7d vox8=%7d" % (lab, s.sum(), vox(X, Y, Z)))
    X, Y, Z = to_xyz(y[m], a[m] / 100.0, d[m])
    print("   both  n=%7d vox8=%7d" % (m.sum(), vox(X, Y, Z)))
