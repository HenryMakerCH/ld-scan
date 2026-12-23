#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点云几何自检 / 标定：RANSAC 提取主导平面，量平面度、法向、残差，反推安装误差。

用法: python analyze_cloud.py scans/run_sweep_8p scans/run_sweep_16p scans/run_multi
"""
import argparse
from pathlib import Path

import numpy as np

from refine import load_npz
from scan_low import to_xyz


def ransac_planes(P, iters=400, tol=12.0, max_planes=8, rng=None, sub=80000):
    """逐个找最大平面并剔掉内点。返回 [(normal, d, mask), ...]"""
    rng = rng or np.random.default_rng(0)
    n = len(P)
    alive = np.ones(n, dtype=bool)
    out = []
    for _ in range(max_planes):
        idx = np.flatnonzero(alive)
        if len(idx) < 5000:
            break
        if len(idx) > sub:
            idx = idx[rng.choice(len(idx), sub, replace=False)]
        Q = P[idx]
        best = None
        for _ in range(iters):
            i3 = rng.choice(len(Q), 3, replace=False)
            a, b, c = Q[i3]
            nrm = np.cross(b - a, c - a)
            ln = np.linalg.norm(nrm)
            if ln < 1e-9:
                continue
            nrm /= ln
            d = nrm @ a
            dist = np.abs(Q @ nrm - d)
            cnt = int((dist < tol).sum())
            if best is None or cnt > best[0]:
                best = (cnt, nrm, d)
        if best is None:
            break
        cnt, nrm, d = best
        # 用全量数据评估
        dist_all = np.abs(P @ nrm - d)
        mask = alive & (dist_all < tol)
        if mask.sum() < 3000:
            break
        # 最小二乘精修（对全量内点做 SVD 拟合）
        Pi = P[mask]
        cen = Pi.mean(axis=0)
        u, s, vt = np.linalg.svd(Pi - cen, full_matrices=False)
        nrm = vt[2]
        d = nrm @ cen
        out.append((nrm, d, mask))
        alive &= ~mask
    return out


def plane_stats(P, nrm, d, mask):
    Pi = P[mask]
    res = Pi @ nrm - d
    # 面内两个方向
    u = np.cross(nrm, [0, 0, 1.0])
    if np.linalg.norm(u) < 1e-6:
        u = np.cross(nrm, [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(nrm, u)
    a, b = Pi @ u, Pi @ v
    return dict(n=int(mask.sum()), rms=float(np.sqrt((res ** 2).mean())),
                p95=float(np.percentile(np.abs(res), 95)),
                ztilt_deg=float(np.degrees(np.arcsin(np.clip(nrm[2], -1, 1)))),
                ext_u=float(np.percentile(a, 99) - np.percentile(a, 1)),
                ext_v=float(np.percentile(b, 99) - np.percentile(b, 1)),
                center=Pi.mean(axis=0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--tol", type=float, default=12.0)
    ap.add_argument("--max-planes", type=int, default=8)
    ap.add_argument("--iters", type=int, default=400)
    ap.add_argument("--max-range", type=float, default=3500.0)
    args = ap.parse_args()

    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    m = (d > 20) & (d < args.max_range)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], axis=1)
    print(f"[analyze] {len(P)} 点  范围 X[{X.min():.0f},{X.max():.0f}] Y[{Y.min():.0f},{Y.max():.0f}] Z[{Z.min():.0f},{Z.max():.0f}]")

    planes = ransac_planes(P, iters=args.iters, tol=args.tol, max_planes=args.max_planes)
    print(f"[analyze] 找到 {len(planes)} 个主导平面 (tol={args.tol} mm)：")
    print("  #  点数    平面度RMS  p95   法向                       法向与Z夹角  范围(2轴 mm)        中心")
    for k, (nrm, d, mask) in enumerate(planes):
        st = plane_stats(P, nrm, d, mask)
        print("  %d %7d  %6.2f mm %5.1f  (%+.4f %+.4f %+.4f)  %+7.2f°   %5.0f × %5.0f   (%6.0f,%6.0f,%6.0f)"
              % (k + 1, st["n"], st["rms"], st["p95"], nrm[0], nrm[1], nrm[2],
                 st["ztilt_deg"], st["ext_u"], st["ext_v"], *st["center"]))

    # 地面/天花板 = 法向接近 ±Z 的大平面
    for k, (nrm, d, mask) in enumerate(planes):
        if abs(nrm[2]) > 0.9 and mask.sum() > 20000:
            zc = float(np.median(P[mask][:, 2]))
            print(f"[analyze] 水平面 #{k+1}: z≈{zc:.1f} mm, 法向z={nrm[2]:+.5f} → 与竖直轴偏 {np.degrees(np.arccos(min(1,abs(nrm[2])))):.2f}°")

    # 视角/量程统计
    r = np.hypot(X, Y)
    print(f"[analyze] 水平距离 p50={np.percentile(r,50):.0f} p95={np.percentile(r,95):.0f} max={r.max():.0f} mm")


if __name__ == "__main__":
    main()
