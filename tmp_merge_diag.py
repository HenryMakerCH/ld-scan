#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三片合并诊断：每片着色叠加图（俯视/侧视）+ 天花板、主墙平面一致性"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from merge_multi import cloud_from, apply_T

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
base = cloud_from(tj["base"], None, 20.0)
adds = []
for a in tj["adds"]:
    P = cloud_from(a["dir"], a["trim_yaw"], 20.0)
    adds.append((a["dir"], apply_T(P, np.array(a["T"]))))

parts = [("rs(base)", base, "tab:blue")] + [(d.split("/")[-1], P, c) for (d, P), c in zip(adds, ["tab:orange", "tab:green"])]
for n, P, c in parts:
    print("%-14s %7d pts" % (n, len(P)))

fig, axes = plt.subplots(1, 2, figsize=(16, 8))
for ax, (i, j, xl, yl, ttl) in zip(axes, [(0, 1, "X mm", "Y mm", "top (XY)"), (1, 2, "Y mm", "Z mm", "side (YZ)")]):
    for n, P, c in parts:
        ax.scatter(P[::3, i], P[::3, j], s=1, c=c, label=n, alpha=0.5)
    ax.set_xlabel(xl); ax.set_ylabel(yl); ax.set_title(ttl); ax.set_aspect("equal"); ax.legend(markerscale=8)
plt.tight_layout(); plt.savefig("scans/merge_rs_rc_rc5/diag_overlay.png", dpi=110)
print("wrote diag_overlay.png")


def fit_plane(P):
    c = P.mean(0)
    u, s, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    resid = (P - c) @ n
    return n, c, resid


print("\n--- 水平面（天花板）各片拟合 ---")
for n_, P, c in parts:
    sel = P[P[:, 2] > 1700]
    if len(sel) < 200:
        print("%-14s 天花板点太少 %d" % (n_, len(sel))); continue
    nn, cc, rs = fit_plane(sel)
    print("%-14s n=%6d  法向 (%.4f, %.4f, %.4f) 倾角 %.2f°  过点 z@%.0f 残差 std %.2f mm" %
          (n_, len(sel), nn[0], nn[1], nn[2], np.degrees(np.arccos(nn[2])),
           cc[0] * 0 + cc[2], rs.std()))

print("\n--- 竖直主墙（|nz|<0.2 且点数最多方向）各片拟合 ---")
for n_, P, c in parts:
    # 用 rs 的墙面方位做统一筛选：先找各片 x<0 的大平面
    sel = P[P[:, 2] < 1200]
    # 粗搜法向方位角，取残差最小
    best = None
    for ang in np.arange(0, 180, 1.0):
        t = np.radians(ang); nrm = np.array([np.cos(t), np.sin(t), 0.0])
        r = sel @ nrm
        s = r.std()
        if best is None or s < best[0]:
            best = (s, nrm)
    nrm = best[1]; r = sel @ nrm
    med = np.median(r)
    inl = np.abs(r - med) < 30
    if inl.sum() > 100:
        nn, cc, rs = fit_plane(sel[inl])
        print("%-14s n=%6d  法向 (%.4f, %.4f, %.4f)  方位 %.2f°  d=%.1f  残差 std %.2f mm" %
              (n_, inl.sum(), nn[0], nn[1], nn[2], np.degrees(np.arctan2(nn[1], nn[0])),
               cc @ nn, rs.std()))
    else:
        print("%-14s 主墙内点太少" % n_)
