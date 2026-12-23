#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最低数十层（8mm 层）+ 地面高度图"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import open3d as o3d

P = np.asarray(o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply").points)
z = P[:, 2]
zmin = np.floor(z.min() / 8) * 8
print("zmin %.0f ; 最底 40 层（8 mm 层）:" % zmin)
print(" lev    z 范围           n      x p10/p50/p90         y p10/p50/p90     r p50")
for k in range(40):
    a = zmin + 8 * k; b = a + 8
    s = (z >= a) & (z < b)
    if s.sum() == 0: continue
    q = P[s]
    print(" %2d  %+7.0f..%+7.0f %6d   %6.0f/%6.0f/%6.0f   %6.0f/%6.0f/%6.0f   %5.0f" %
          (k, a, b, s.sum(), *np.percentile(q[:, 0], [10, 50, 90]), *np.percentile(q[:, 1], [10, 50, 90]),
           np.median(np.hypot(q[:, 0], q[:, 1]))))

# 地面高度图：50mm XY 网格取每格最低 z（5 分位）
low = z < -600
G = {}
gx = np.floor(P[low, 0] / 50).astype(int); gy = np.floor(P[low, 1] / 50).astype(int)
kk = gx * 100000 + gy
o = np.argsort(kk)
kk_s = kk[o]; z_s = z[low][o]
u, st, cnt = np.unique(kk_s, return_index=True, return_counts=True)
xs, ys, zz = [], [], []
for i in range(len(u)):
    seg = z_s[st[i]:st[i] + cnt[i]]
    xs.append((u[i] // 100000) * 50 + 25); ys.append((u[i] % 100000) * 50 + 25); zz.append(np.percentile(seg, 10))
print("地面网格数", len(u))
fig, ax = plt.subplots(figsize=(9, 8))
s = ax.scatter(xs, ys, c=zz, s=6, cmap="turbo")
plt.colorbar(s, label="low z per 50mm cell (mm)")
ax.set_aspect("equal"); ax.set_title("rc4 floor height map (z p10 per 50mm cell)")
plt.savefig("scans/room_center_4/floor_height_map.png", dpi=110, bbox_inches="tight")
print("saved floor_height_map.png")
