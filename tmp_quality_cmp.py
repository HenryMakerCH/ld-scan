#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""几个扫描的质量对比：地面/天花板平面残差、柱差、两趟一致"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz


def plane_res(P, tol=25.0):
    """对点集做最小二乘平面拟合（迭代剔除离群）→ 残差 std (mm)"""
    P = P[np.isfinite(P).all(1)]
    c = P.mean(0)
    for _ in range(4):
        Q = P - c
        _, _, vt = np.linalg.svd(Q[::max(1, len(Q) // 20000)], full_matrices=False)
        n = vt[-1]
        r = Q @ n
        keep = np.abs(r) < tol
        if keep.sum() < 100:
            break
        P = P[keep]
        c = P.mean(0)
    return float(r[keep].std()), len(P)


for run in ("scans/run_20261224_201128", "scans/run_20261224_202452"):
    y, a, d, c, p, meta = load_npz([run])
    m = (d > 20) & (d < 3500) & (np.abs(y) <= 90)
    X, Y, Z = to_xyz(y[m], a[m] / 100.0, d[m])
    lowq = Z < np.percentile(Z, 8)
    hiq = Z > np.percentile(Z, 94)
    fr, nf = plane_res(np.c_[X, Y, Z][lowq])
    cr, nc = plane_res(np.c_[X, Y, Z][hiq])
    print("%-28s n=%7d  n=%7d 地面残差 std %.2f mm (n=%d)  天花板残差 std %.2f mm (n=%d)" %
          (run.split("/")[-1], m.sum(), 0, fr, nf, cr, nc))
