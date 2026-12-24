#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
扫描后处理：覆盖率报告 + 端部柱间差 + 两趟一致性 + 裁剪 → 8 mm 体素点云 + 画廊。

用法: python post_scan.py scans/run_20261223_213000 [--trim-yaw 90] [--voxel 8] [--out DIR]

  --trim-yaw  只保留 |yaw|<=该值（外扩 ±91 扫场裁到 ±90；0=不裁）
  --out       输出目录（默认 = 扫描目录本身）
"""
import argparse
from pathlib import Path

import numpy as np

from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz


def col_diffs(y, a, d, pp, ylim, ystep=0.25):
    """每 pass 逐 yaw 柱与相邻柱的中位 |Δd|（看端部是否劣化）"""
    iy = np.floor((y + ylim) / ystep).astype(int)
    ny = int(round(2 * ylim / ystep))
    ie = (a // 50) % 720
    ok = (iy >= 0) & (iy < ny)
    out = {}
    for lab in np.unique(pp):
        sel = (pp == lab) & ok
        k = iy[sel] * 720 + ie[sel]
        o = np.argsort(k, kind="stable"); ks = k[o]; ds = d[sel][o]
        cnt = np.bincount(ks, minlength=ny * 720)
        st = np.concatenate([[0], np.cumsum(cnt)])
        g = np.full(ny * 720, np.nan)
        for i in np.where(cnt > 0)[0]:
            g[i] = np.median(ds[st[i]:st[i + 1]])
        g = g.reshape(ny, 720)
        dd = []
        for i in range(ny - 1):
            both = np.isfinite(g[i]) & np.isfinite(g[i + 1])
            # 公共格太少（粗扫一趟每列只有 ~240 格/720）时这列差值没意义 → nan
            dd.append(np.median(np.abs(g[i][both] - g[i + 1][both])) if both.sum() >= 60 else np.nan)
        dd = np.array(dd)
        out[lab] = dd
    return out


def postprocess(run, trim_yaw=90.0, voxel=8.0, out=""):
    """对扫描目录做后处理；返回统计 dict。scan_low.py 扫完会直接调这个函数。"""
    yaw, a100, d, c, p, meta = load_npz([run])
    m = (d > 20) & (d < 3500)
    trim = trim_yaw if trim_yaw and trim_yaw > 0 else None
    if trim:
        m &= np.abs(yaw) <= trim
    y = yaw[m]; a = a100[m]; dd = d[m]; pp = p[m]
    print("raw %d → 有效 %d%s" % (len(yaw), len(y), ("（裁 |yaw|<=%.0f°）" % trim) if trim else ""))
    ai = (a // 50) % 720
    ylim = trim if trim else 90.0
    ny = int(round(2 * ylim / 0.25))
    iy = np.floor((y + ylim) / 0.25).astype(int)
    ok = (iy >= 0) & (iy < ny)

    # --- 覆盖率（0.25° × 0.5°，只算有效样本）
    print("\n覆盖率（0.25°×0.5°，%d 列 × 720 仰角）:" % ny)
    filled = {}
    for lab in list(np.unique(pp)) + ["both"]:
        sel = ok if lab == "both" else (ok & (pp == lab))
        u = np.unique(iy[sel] * 720 + ai[sel])
        colcnt = np.bincount(u // 720, minlength=ny)
        filled[lab] = u.size
        print("  %-5s n=%7d  覆盖 %5.1f%%  列内格数 min %3d p5 %3.0f 中位 %3.0f" %
              (str(lab), sel.sum(), 100 * u.size / (ny * 720), colcnt.min(),
               np.percentile(colcnt, 5), np.median(colcnt)))

    # --- 端部柱间差
    print("\n相邻 yaw 柱差（中位 |Δd|, mm）:")
    for lab, arr in col_diffs(y, a, dd, pp, ylim).items():
        print("  pass %s: p50 %.1f p95 %.1f max %.1f | 两端 12 柱 %s … %s" %
              (str(lab), np.nanmedian(arr), np.nanpercentile(arr, 95), np.nanmax(arr),
               np.round(arr[:12], 1), np.round(arr[-12:], 1)))

    # --- 两趟一致性（0.5°×0.5° 中位）
    if len(np.unique(pp)) > 1:
        iy5 = np.floor((y + ylim) / 0.5).astype(int)
        ok5 = (iy5 >= 0) & (iy5 < int(round(2 * ylim / 0.5)))
        k = iy5[ok5] * 720 + ai[ok5]; v = dd[ok5]; q = pp[ok5]
        d0 = {}; d1 = {}
        for kk, vv, qq in zip(k, v, q):
            (d0 if qq == 0 else d1).setdefault(kk, []).append(vv)
        common = set(d0) & set(d1)
        if common:
            dif = np.array([np.median(d0[c_]) - np.median(d1[c_]) for c_ in common])
            print("\n两趟同格差: n=%d 中位 %.1f std %.1f | 一致(<20mm) %.1f%%" %
                  (len(dif), np.median(dif), dif.std(), 100 * (np.abs(dif) <= 20).mean()))

    # --- 8 mm 体素均值 + PLY + 画廊
    X, Y, Z = to_xyz(y, a / 100.0, dd)
    P = np.stack([X, Y, Z], 1)
    vs = voxel
    kk = np.floor(P / vs).astype(np.int64)
    key = kk[:, 0] * 4_000_000_000 + kk[:, 1] * 200_000 + kk[:, 2]
    o = np.argsort(key, kind="stable"); ks = key[o]; Ps = P[o]
    u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
    Q = np.add.reduceat(Ps, st, axis=0) / cnt[:, None]
    D = np.linalg.norm(Q, axis=1)
    outdir = Path(out) if out else Path(run)
    outdir.mkdir(parents=True, exist_ok=True)
    n = write_ply_xyz(outdir / "fine_voxel.ply", Q[:, 0], Q[:, 1], Q[:, 2], D)
    print("\n体素 %.0f mm → %d 点，写出 %s" % (vs, n, outdir / "fine_voxel.ply"))
    render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], D, outdir / "shots", prefix="fine_voxel")
    print("画廊 → %s" % (outdir / "shots"))
    return dict(samples=int(len(y)), voxels=int(n), cells={k: int(v) for k, v in filled.items()})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--trim-yaw", type=float, default=90.0, help="只保留 |yaw|<=该值（0=不裁）")
    ap.add_argument("--voxel", type=float, default=8.0)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    postprocess(a.run, a.trim_yaw, a.voxel, a.out)


if __name__ == "__main__":
    main()
