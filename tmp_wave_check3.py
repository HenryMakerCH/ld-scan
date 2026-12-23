#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单环检查：同一仰角环上的点，半径随方位是否正弦摆动（波浪）。"""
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
    for center in (263.30, 265.60, 258.0):
        s = top & (np.abs(E - center) < 0.04) & (r > 300) & (r < 900)
        rr = r[s]; aa = az[s]
        print("elev %.2f±0.04: n=%d  r mean %.1f std %.2f (min %.1f max %.1f)" % (center, s.sum(), rr.mean(), rr.std(), rr.min(), rr.max()))
        if len(rr) > 20:
            o = np.argsort(aa)
            seg = rr[o]
            print("   r sorted-by-az first 40:", np.round(seg[:40], 1))
            print("   step:", np.round(np.diff(seg[:25]), 1))


if __name__ == "__main__":
    main()
