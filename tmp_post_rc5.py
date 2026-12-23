#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""room_center_5 后处理：裁剪到 ±90 → 覆盖/一致性统计 → voxel 8mm 输出 + 画廊"""
import json
from pathlib import Path
import numpy as np

from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz

OUT = Path("scans/room_center_5")
yaw, a100, d, c, p, meta = load_npz([OUT])
print("raw samples", len(yaw), "yaw range %.2f..%.2f" % (yaw.min(), yaw.max()))
m = (d > 20) & (d < 3500)
y = yaw[m]; a = a100[m] // 50 % 720; dd = d[m]; pp = p[m]
print("valid", m.sum(), "| yaw bins 0.25°:")

# 覆盖率（0.25° yaw × 0.5° elev，只统计 |yaw|<=90）
t = np.abs(y) <= 90.0
yt = y[t]; at = a[t]
for lab, sel in [("pass1", pp[t] == 0), ("pass2", pp[t] == 1), ("both", np.ones(t.sum(), bool))]:
    iy = np.floor((yt[sel] + 90) / 0.25).astype(int); ok = (iy >= 0) & (iy < 720)
    u = np.unique(iy[ok] * 720 + at[sel][ok]); cnt = np.bincount(u // 720, minlength=720)
    print("  %-5s n=%7d 覆盖 min %3d p5 %3d 中位 %3d 平均 %.1f%%" %
          (lab, sel.sum(), cnt.min(), np.percentile(cnt, 5), np.median(cnt), 100 * cnt.mean() / 720))

# 两趟一致性（0.5°×0.5° 中位数）
iy = np.floor((y + 90) / 0.5).astype(int)
ok = (iy >= 0) & (iy < 360) & (np.abs(y) <= 90)
k = iy[ok] * 720 + a[ok]
v = dd[ok]; q = pp[ok]
d0 = {}; d1 = {}
for kk, vv, qq in zip(k, v, q):
    (d0 if qq == 0 else d1).setdefault(kk, []).append(vv)
common = set(d0) & set(d1)
dif = np.array([np.median(d0[c]) - np.median(d1[c]) for c in common])
print("pass1-pass2 同格差: n=%d 中位 %.1f std %.1f | p10 %.1f p90 %.1f | |>20mm| %.1f%%" %
      (len(dif), np.median(dif), dif.std(), *np.percentile(dif, [10, 90]), 100 * (np.abs(dif) > 20).mean()))

# voxel 8 mm（裁剪到 ±90）
X, Y, Z = to_xyz(y[t], a100[m][t] / 100.0, dd[t])
P = np.stack([X, Y, Z], 1)
print("trim pts", len(P))
vs = 8.0
kk = np.floor(P / vs).astype(np.int64)
key = kk[:, 0] * 4_000_000_000 + kk[:, 1] * 200_000 + kk[:, 2]
o = np.argsort(key, kind="stable"); ks = key[o]; Ps = P[o]
u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
Q = np.add.reduceat(Ps, st, axis=0) / cnt[:, None]
print("voxel 8mm →", len(Q), "pts")
ddq = np.linalg.norm(Q, axis=1)
n = write_ply_xyz(OUT / "fine_voxel.ply", Q[:, 0], Q[:, 1], Q[:, 2], ddq)
print("wrote fine_voxel.ply", n)
render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], ddq, OUT / "shots", prefix="fine_voxel")
print("gallery ok")
