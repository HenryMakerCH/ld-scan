#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""接缝检查：yaw=±90 两端其实是同一条物理射线（elev e ↔ 720-e），比对两端的中位距离差"""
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
    for w in (1, 2, 4, 8, 16, 32):
        A = G[720 - w:720, :]
        B = G[0:w, ::-1][::-1, :]          # yaw bin 镜像，elev 反向
        B = G[0:w, :][:, ::-1]
        B = B[::-1, :]
        both = np.isfinite(A) & np.isfinite(B)
        if both.sum() > 100:
            diff = (A - B)[both]
            print("  接缝 ±%.2f°: n=%6d  Δd 中位 %+6.1f mm  |Δ|>20mm %4.1f%%  std %5.1f" %
                  (w * 0.25, both.sum(), np.median(diff), 100 * (np.abs(diff) > 20).mean(), diff.std()))
    # 内部对照：yaw=+30 与 +32 的镜像配对（同类物理面，无接缝）
    A = G[480:480 + 16, :]; B = G[480 + 16:480 + 32, :]
    both = np.isfinite(A) & np.isfinite(B)
    diff = (A - B)[both]
    print("  内部对照 (+30..+34 相邻 4°): n=%d  Δd 中位 %+.1f mm |Δ|>20mm %.1f%%" %
          (both.sum(), np.median(diff), 100 * (np.abs(diff) > 20).mean()))
