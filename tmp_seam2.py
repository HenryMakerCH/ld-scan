#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""接缝检查：yaw=±90 两端的扫描平面是同一条物理平面（差 180°）→ 找出正确配对并比对距离"""
import sys
import numpy as np
from refine import load_npz

for path in sys.argv[1:]:
    yaw, a100, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500)
    y = yaw[m]; e = a100[m] / 100.0; dd = d[m]
    iy = np.floor((y + 90) / 0.25).astype(int)
    ie = np.floor((e % 360) / 0.5).astype(int) % 720
    ok = (iy >= 0) & (iy < 720)
    key = iy[ok] * 720 + ie[ok]
    o = np.argsort(key, kind="stable")
    ks = key[o]; ds = dd[ok][o]
    u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
    en = np.r_[st[1:], len(ks)]
    med = np.array([np.median(ds[st[i]:en[i]]) for i in range(len(u))])
    G = np.full(720 * 720, np.nan); G[u] = med; G = G.reshape(720, 720)   # [yaw, elev]

    print("==", path.split("/")[-1])
    w = 8   # 接缝 ±2°
    A = G[720 - w:720, :]
    for tag, B in (("elev 同号", G[0:w, :]),
                   ("elev+180", np.roll(G[0:w, :], 360, axis=1)),
                   ("elev 反向", G[0:w, :][:, ::-1]),
                   ("elev+180 反向", np.roll(G[0:w, :][:, ::-1], 360, axis=1))):
        both = np.isfinite(A) & np.isfinite(B)
        diff = (A - B)[both]
        print("  配对 %-14s n=%6d  中位 %+8.1f mm  |Δ|<20mm %5.1f%%" %
              (tag, both.sum(), np.median(diff), 100 * (np.abs(diff) < 20).mean()))
    A2 = G[712:720, :]; B2 = G[704:712, :]
    both = np.isfinite(A2) & np.isfinite(B2)
    print("  对照（同端相邻 2°）n=%d 中位 %+.1f mm |Δ|<20mm %.1f%%" %
          (both.sum(), np.median((A2 - B2)[both]), 100 * (np.abs((A2 - B2)[both]) < 20).mean()))
