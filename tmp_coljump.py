#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相邻 yaw 柱之间的一致性：看扫描末端（±90）附近柱间是否突变"""
import sys
import numpy as np
from refine import load_npz

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_4"
yaw, a100, d, c, p, meta = load_npz([path])
m = (d > 20) & (d < 3500)
Yw = yaw[m]; E = a100[m] / 100.0; D = d[m].astype(float); PP = p[m]

# 每个 pass：yaw 0.25° bins（720），elev 0.5° bins，中位 d
def grid(sel):
    iy = np.floor((Yw[sel] + 90) / 0.25).astype(int)
    ie = np.floor(E[sel] / 0.5).astype(int) % 720
    ok = (iy >= 0) & (iy < 720)
    k = iy[ok] * 720 + ie[ok]; dd = D[sel][ok]
    o = np.argsort(k, kind="stable"); kk = k[o]; ds = dd[o]
    b = np.bincount(kk, minlength=720 * 720)
    st = np.concatenate([[0], np.cumsum(b)])
    g = np.full(720 * 720, np.nan)
    for i in np.where(b > 0)[0]:
        g[i] = np.median(ds[st[i]:st[i + 1]])
    return g.reshape(720, 720)

for lab in (0, 1):
    G = grid(PP == lab)
    print("=== pass", lab)
    # 逐柱与相邻柱的差
    diffs = []
    for i in range(719):
        a, b = G[i], G[i + 1]
        both = np.isfinite(a) & np.isfinite(b)
        if both.sum() > 100:
            diffs.append((i, np.median(np.abs(a[both] - b[both]))))
        else:
            diffs.append((i, np.nan))
    dd = np.array([x[1] for x in diffs])
    print("  全部柱间中位差: p50 %.1f p95 %.1f max %.1f" % (np.nanmedian(dd), np.nanpercentile(dd, 95), np.nanmax(dd)))
    # 打印两端的柱间差
    print("  端部 −90 起前 12 柱:", np.round(dd[:12], 1))
    print("  端部 +90 前 12 柱 :", np.round(dd[-12:], 1))
    # 找最大的几个
    idx = np.argsort(np.nan_to_num(dd, nan=0))[::-1][:6]
    print("  最大柱间差(柱号→yaw):", [(int(i), round(-90 + i * 0.25, 1), round(dd[i], 1)) for i in idx])
