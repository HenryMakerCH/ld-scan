#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""理论检查 v2：0.25°×0.5° 中位数网格上，两趟间的残余 yaw 偏移 δ*(yaw)"""
import sys
import numpy as np
from refine import load_npz
from scan_low import to_xyz

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center/raw.npz"
yaw, a100, d, c, p, meta = load_npz([path])
m = (d > 20) & (d < 3500)
Yw = yaw[m]; E = a100[m] / 100.0; D = d[m].astype(np.float64); PP = p[m]
print("file:", path, "n:", len(Yw))

# 0.25° yaw 柱 (720), 0.5° 仰角格 (720)
iy = np.floor((Yw + 90) / 0.25).astype(np.int64)
ie = np.floor(E / 0.5).astype(np.int64) % 720
ok = (iy >= 0) & (iy < 720) & (ie >= 0) & (ie < 720)

def medgrid(sel):
    g = np.full(720 * 720, np.nan)
    k = iy[sel] * 720 + ie[sel]
    dd = D[sel]
    o = np.argsort(k, kind="stable")
    kk = k[o]; ds = dd[o]
    b = np.bincount(kk, minlength=720 * 720)
    st = np.concatenate([[0], np.cumsum(b)])
    for kk_ in np.where(b > 0)[0]:
        g[kk_] = np.median(ds[st[kk_]:st[kk_ + 1]])
    return g.reshape(720, 720)

G0 = medgrid(ok & (PP == 0)); G1 = medgrid(ok & (PP == 1))
print("yaw0   δ*(°)   med|Δd|(mm)   列数有效")
for y0 in range(-88, 89, 8):
    i0 = int(np.floor((y0 + 90) / 0.25))
    w = 12  # ±3° 窗口
    lo, hi = max(0, i0 - w), min(720, i0 + w)
    best = (1e9, 0)
    for sh in range(-12, 13):     # ±3° 搜索
        seg0 = G0[lo:hi]
        seg1 = np.roll(G1, sh, axis=0)[lo:hi]
        diff = np.abs(seg0 - seg1)
        v = np.isfinite(diff).sum()
        if v < 500: continue
        med = np.nanmedian(diff)
        if med < best[0]: best = (med, sh)
    print("%+5.0f  %+6.2f   %7.1f   %d" % (y0, best[1] * 0.25, best[0], np.isfinite(G0[lo:hi]).sum()))
