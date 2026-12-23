#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
噪声结构分析：对一个大平面（默认天花板），看残差是白噪声还是跟仰角/方位角有关的结构
（比如 LD19 逐点角度线性插值导致的周期纹）。

用法: python analyze_noise.py scans/run_slow10_2p [--zmin 900 --zmax 1010]
"""
import argparse
import numpy as np

from refine import load_npz
from scan_low import to_xyz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--zmin", type=float, default=900.0)
    ap.add_argument("--zmax", type=float, default=1010.0)
    ap.add_argument("--rmax", type=float, default=1500.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    m = (d > 20) & (d < 3500)
    yaw, a100, d = yaw[m], a100[m].astype(float), d[m]
    elev = a100 / 100.0
    X, Y, Z = to_xyz(yaw, elev, d)
    sel = (Z > args.zmin) & (Z < args.zmax) & (np.hypot(X, Y) < args.rmax)
    print(f"[noise] 选中天花板候选点 {sel.sum()}")
    P = np.stack([X[sel], Y[sel], Z[sel]], 1)
    # 迭代 SVD 平面拟合 + 3σ 剔除
    keep = np.ones(len(P), bool)
    for _ in range(4):
        cen = P[keep].mean(0)
        u, s, vt = np.linalg.svd(P[keep] - cen, full_matrices=False)
        n = vt[2]
        r = (P - cen) @ n
        sd = r[keep].std()
        keep = np.abs(r) < 3 * sd
    r = r[keep]
    ev = elev[sel][keep]
    yw = yaw[sel][keep]
    print(f"[noise] 平面内点 {keep.sum()}  法向=({n[0]:+.4f} {n[1]:+.4f} {n[2]:+.4f})  残差 std={r.std():.2f} mm  MAD={np.median(np.abs(r-np.median(r))):.2f}")
    print(f"[noise] 残差均值 {r.mean():+.2f} mm, p1/p99 = {np.percentile(r,1):+.1f} / {np.percentile(r,99):+.1f}")

    # 残差 vs 仰角（0.5° bins）
    eb = np.floor(ev / 0.5).astype(int) % 720
    em = np.bincount(eb, weights=r, minlength=720) / np.maximum(1, np.bincount(eb, minlength=720))
    cnt_e = np.bincount(eb, minlength=720)
    valid = cnt_e > 50
    print(f"[noise] 按仰角 0.5° 分箱后的均值波动: std={em[valid].std():.2f} mm (mean across bins), 极差 {em[valid].min():+.1f}..{em[valid].max():+.1f}")
    # FFT 找周期
    x = em[valid] - em[valid].mean()
    if len(x) > 32:
        f = np.abs(np.fft.rfft(x))
        k = np.argmax(f[1:]) + 1
        print(f"[noise] 仰角方向最强周期: {len(x)/k:.2f} 个bin = {len(x)/k*0.5:.3f}°  幅度 {2*f[k]/len(x):.2f} mm")

    # 残差 vs yaw（0.5° bins）
    yb = np.minimum(np.floor((yw + 90) / 0.5).astype(int), 359)
    ymean = np.bincount(yb, weights=r, minlength=360) / np.maximum(1, np.bincount(yb, minlength=360))
    cnt_y = np.bincount(yb, minlength=360)
    vy = cnt_y > 50
    print(f"[noise] 按 yaw 0.5° 分箱后的均值波动: std={ymean[vy].std():.2f} mm, 极差 {ymean[vy].min():+.1f}..{ymean[vy].max():+.1f}")

    # 残差 vs 距离
    dd = d[sel][keep]
    for lo, hi in [(0, 500), (500, 1000), (1000, 1500)]:
        s = (dd >= lo) & (dd < hi)
        if s.sum() > 100:
            print(f"[noise] 距离 {lo}-{hi} mm: n={s.sum():6d} std={r[s].std():.2f} mm")

    if args.out:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(12, 9), dpi=110)
        ax[0].plot(np.arange(720) * 0.5, em, ".", ms=1.5)
        ax[0].set_title("residual mean vs elevation bin (0.5°)"); ax[0].set_xlabel("elevation deg"); ax[0].set_ylabel("mm")
        ax[1].plot(np.arange(360) * 0.5, ymean, ".", ms=1.5)
        ax[1].set_title("residual mean vs yaw bin (0.5°)"); ax[1].set_xlabel("yaw deg")
        ax[2].hist(r, bins=120)
        ax[2].set_title(f"residual histogram  std={r.std():.2f} mm")
        plt.tight_layout()
        plt.savefig(args.out)
        print("[noise] 图:", args.out)


if __name__ == "__main__":
    main()
