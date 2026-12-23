#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""δ(yaw) 细扫（1° 步长，±1.5° 窗口）看是否有丢步造成的阶跃"""
import sys
import numpy as np
from refine import load_npz

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_4/raw.npz"
lo_y = float(sys.argv[2]) if len(sys.argv) > 2 else -30.0
hi_y = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
yaw, a100, d, c, p, meta = load_npz([path])
m = (d > 20) & (d < 3500)
Yw = yaw[m]; E = a100[m] / 100.0; D = d[m].astype(np.float64); PP = p[m]
iy = np.floor((Yw + 90) / 0.25).astype(np.int64)
ie = np.floor(E / 0.5).astype(np.int64) % 720
ok = (iy >= 0) & (iy < 720) & (ie >= 0) & (ie < 720)

def medgrid(sel):
    g = np.full(720 * 720, np.nan)
    k = iy[sel] * 720 + ie[sel]; dd = D[sel]
    o = np.argsort(k, kind="stable"); kk = k[o]; ds = dd[o]
    b = np.bincount(kk, minlength=720 * 720)
    st = np.concatenate([[0], np.cumsum(b)])
    for kk_ in np.where(b > 0)[0]:
        g[kk_] = np.median(ds[st[kk_]:st[kk_ + 1]])
    return g.reshape(720, 720)

G0 = medgrid(ok & (PP == 0)); G1 = medgrid(ok & (PP == 1))
print("file", path)
for y0 in np.arange(lo_y, hi_y + 0.01, 1.0):
    i0 = int(np.floor((y0 + 90) / 0.25)); w = 6
    lo, hi = max(0, i0 - w), min(720, i0 + w)
    best = (1e9, 0)
    for sh in range(-8, 9):
        diff = np.abs(G0[lo:hi] - np.roll(G1, sh, axis=0)[lo:hi])
        if np.isfinite(diff).sum() < 300: continue
        med = np.nanmedian(diff)
        if med < best[0]: best = (med, sh)
    print("%+6.1f  δ=%+5.2f  med|Δd|=%5.1f" % (y0, best[1] * 0.25, best[0]))
