#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""天花板点云顶视「波浪形」的机理检查（临时诊断脚本 v2）。"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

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
    eps = np.abs(E - 270.0)          # 离天顶的仰角差
    sel = top & (r > 250) & (r < 1100) & (eps < 15)
    print("ceiling annulus pts", sel.sum())
    A = sel & (E < 270)   # 天顶前
    B = sel & (E > 270)   # 天顶后
    print("branch A(<270)", A.sum(), "branch B(>270)", B.sum())
    ra = r[A]; rb = r[B]
    bins = np.arange(250, 1100, 5)
    ha, _ = np.histogram(ra, bins); hb, _ = np.histogram(rb, bins)

    def peaks(h):
        idx = [i for i in range(2, len(h) - 2) if h[i] >= h[i - 1] and h[i] >= h[i + 1] and h[i] > h.max() * 0.15]
        return [bins[i] for i in idx]
    pa, pb = peaks(ha), peaks(hb)
    print("A 环峰半径 (mm):", np.round(pa).astype(int)[:30])
    print("B 环峰半径 (mm):", np.round(pb).astype(int)[:30])
    if len(pa) > 1: print("A 环间距 中位 %.1f mm" % np.median(np.diff(pa)))
    if len(pb) > 1: print("B 环间距 中位 %.1f mm" % np.median(np.diff(pb)))

    fig, axs = plt.subplots(1, 2, figsize=(13, 6))
    ax = axs[0]
    win = top & (np.abs(X) < 80) & (np.abs(Y - 300) < 80)
    ax.scatter(X[win & (E < 270)], Y[win & (E < 270)], s=6, c="tab:blue", label="elev<270 (A)")
    ax.scatter(X[win & (E > 270)], Y[win & (E > 270)], s=6, c="tab:red", label="elev>270 (B)")
    ax.set_aspect("equal"); ax.legend(); ax.set_title("patch 160mm @ (0,300) colored by branch")
    ax = axs[1]
    ax.plot(bins[:-1], ha, label="A (<270)")
    ax.plot(bins[:-1], hb, label="B (>270)")
    ax.set_xlabel("radius mm"); ax.set_ylabel("count"); ax.legend(); ax.set_title("ring radius histogram (5mm bins)")
    plt.tight_layout(); plt.savefig("scans/room_center/ceil_branch_wave.png", dpi=120, bbox_inches="tight")
    print("saved")


if __name__ == "__main__":
    main()
