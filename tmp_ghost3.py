#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""重影诊断 v3"""
import sys
import numpy as np


def med_grid(iy, a, d):
    g = np.full(360 * 720, np.nan)
    kk = iy * 720 + a
    order = np.argsort(kk, kind="stable")
    kk_s = kk[order]; d_s = d[order]
    b = np.bincount(kk_s, minlength=360 * 720)
    starts = np.concatenate([[0], np.cumsum(b)])
    for k in np.where(b > 0)[0]:
        v = d_s[starts[k]:starts[k + 1]]
        g[k] = np.median(v)
    return g.reshape(360, 720)


z = np.load(sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_2/raw.npz")
yaw = z["yaw"].astype(float); a100 = z["a100"].astype(np.int64); d = z["d"].astype(float); p = z["p"]
m = (d > 20) & (d < 3500)
for lab in (0, 1):
    s = m & (p == lab)
    y = yaw[s]
    print("pass%d: n=%d yaw span %.2f .. %.2f" % (lab, s.sum(), y.min(), y.max()))
    q = np.array_split(y, 10)
    print("   每 1/10 段 yaw 增量:", [round(q[i][-1] - q[i][0], 1) for i in range(10)])

a = a100[m] // 50 % 720
dd = d[m]; pp = p[m]
iy = np.floor((yaw[m] + 90) / 0.5).astype(int)
ok = (iy >= 0) & (iy < 360)
G0 = med_grid(iy[ok][pp[ok] == 0], a[ok][pp[ok] == 0], dd[ok][pp[ok] == 0])
G1 = med_grid(iy[ok][pp[ok] == 1], a[ok][pp[ok] == 1], dd[ok][pp[ok] == 1])
print("grid valid: pass1 %d pass2 %d" % (np.isfinite(G0).sum(), np.isfinite(G1).sum()))
with np.errstate(invalid="ignore"):
    base = np.abs(G0 - G1)
print("原始对齐 med|diff| %.1f  重叠 %d" % (np.nanmedian(base), np.isfinite(base).sum()))
res = []
for shift in range(0, 720, 2):
    G1s = np.roll(G1, shift, axis=1)
    diff = np.abs(G0 - G1s)
    n = np.isfinite(diff).sum()
    if n < 5000: continue
    res.append((float(np.nanmedian(diff)), n, shift))
res.sort()
for med, n, shift in res[:8]:
    print("shift %3d (%.1f°): overlap %d med|diff| %.1f" % (shift, shift * 0.5, n, med))
