#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合并点云后处理：统计「重叠冗余」→ 体素均值降采样（可选多档），写出 PLY。
用法: python tmp_voxelize.py scans/merge4_rs_rc1_rc5_run221018/merged.ply [--sizes 8,12,16,20] [--out DIR]
"""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from refine import write_ply_xyz, render_gallery_xyz


def read_ply_xyz(path):
    with open(path, "rb") as f:
        hdr = b""
        while b"end_header" not in hdr:
            hdr += f.readline()
        n = int([l for l in hdr.decode().splitlines() if l.startswith("element vertex")][0].split()[-1])
        rec = np.fromfile(f, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")], count=n)
    return np.stack([rec["x"], rec["y"], rec["z"]], 1).astype(np.float64)


def voxel_downsample(P, vs):
    k = np.floor(P / vs).astype(np.int64)
    key = k[:, 0] * 4_000_000_000 + k[:, 1] * 200_000 + k[:, 2]
    o = np.argsort(key, kind="stable")
    ks, Ps = key[o], P[o]
    u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
    Q = np.add.reduceat(Ps, st, axis=0) / cnt[:, None]
    return Q, cnt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ply")
    ap.add_argument("--sizes", default="8,10,12,16,20")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    P = read_ply_xyz(a.ply)
    print("输入 %s: %d 点" % (a.ply, len(P)))

    # 冗余/重叠度：最近邻距离分布
    d = cKDTree(P).query(P, k=2)[0][:, 1]
    print("最近邻距离: p50 %.2f  p90 %.2f  <2mm %.1f%%  <4mm %.1f%%  <8mm %.1f%%" %
          (np.median(d), np.percentile(d, 90), 100 * (d < 2).mean(), 100 * (d < 4).mean(), 100 * (d < 8).mean()))

    out = Path(a.out) if a.out else Path(a.ply).parent
    for vs in [float(x) for x in a.sizes.split(",")]:
        Q, cnt = voxel_downsample(P, vs)
        D = np.linalg.norm(Q, axis=1)
        name = "merged_v%g.ply" % vs
        n = write_ply_xyz(out / name, Q[:, 0], Q[:, 1], Q[:, 2], D)
        print("voxel %4.1f mm → %8d 点（%s）  体素内点数 mean %.1f max %d" %
              (vs, n, name, cnt.mean(), cnt.max()))
        if abs(vs - 12.0) < 1e-6 or abs(vs - 16.0) < 1e-6:
            render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], D, out / ("shots_v%g" % vs), prefix="merged_v%g" % vs)


if __name__ == "__main__":
    main()
