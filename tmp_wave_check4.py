#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单环检查 v4：按半径窗看仰角分布 + 单环半径散度。"""
import numpy as np
from refine import load_npz
from scan_low import to_xyz


def main():
    yaw, a100, d, c, p, meta = load_npz(["scans/room_center"])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)
    E = a100[m] / 100.0
    top = P[:, 2] > 2200
    r = np.hypot(X, Y)
    az = np.degrees(np.arctan2(Y, X))
    for R in (450.0, 700.0, 900.0):
        w = top & (np.abs(r - R) < 12)
        ev = np.round(E[w], 2)
        u, cnt = np.unique(ev, return_counts=True)
        o = np.argsort(cnt)[::-1][:5]
        print("r~%.0f: n=%d  top elev values: %s" % (R, w.sum(), [(float(u[i]), int(cnt[i])) for i in o]))
        # 取最多的那层看看径向散度
        best = u[o[0]]
        s = top & (np.abs(E - best) < 0.005)
        print("   elev=%.2f 全环 n=%d, r mean %.1f std %.1f" % (best, s.sum(), r[s].mean(), r[s].std()))
        if s.sum() > 30:
            rr = r[s]; aa = az[s]
            oo = np.argsort(aa); seg = rr[oo]
            print("   r/az sorted sample:", np.round(seg[:30], 1))


if __name__ == "__main__":
    main()
