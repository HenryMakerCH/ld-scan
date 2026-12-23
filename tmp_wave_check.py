#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""盖板点云顶视「波浪形」的机理检查（临时诊断脚本）。"""
import numpy as np

from refine import load_npz
from scan_low import to_xyz


def main():
    yaw, a100, d, c, p, meta = load_npz(["scans/room_center"])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)
    E = a100[m] / 100.0
    Yw = yaw[m]
    Pm = p[m]
    D = d[m]
    top = P[:, 2] > 2200
    sel = top & (np.abs(X) < 60) & (np.abs(Y - 300) < 40)
    Q = np.stack([X[sel], Y[sel], Z[sel], E[sel], Yw[sel], D[sel], Pm[sel].astype(float)], 1)
    Q = Q[np.argsort(Q[:, 1])]
    print("n=", len(Q))
    step = max(1, len(Q) // 40)
    for r in Q[::step]:
        print("x=%+6.1f y=%6.1f elev=%7.3f yaw=%+9.4f d=%5d pass=%d" % (r[0], r[1], r[3], r[4], r[5], int(r[6])))


if __name__ == "__main__":
    main()
