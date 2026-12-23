#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面高度图 v2（修正负索引编码）"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import open3d as o3d

P = np.asarray(o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply").points)
z = P[:, 2]
low = z < -600
gx = np.floor(P[low, 0] / 50).astype(int) + 100
gy = np.floor(P[low, 1] / 50).astype(int) + 100
key = gx * 1000 + gy
o = np.argsort(key); ks = key[o]; zs = z[low][o]
u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
xs = (u // 1000 - 100) * 50 + 25
ys = (u % 1000 - 100) * 50 + 25
zz = np.array([np.percentile(zs[st[i]:st[i] + cnt[i]], 10) for i in range(len(u))])
print("cells", len(u), "x", xs.min(), xs.max(), "y", ys.min(), ys.max())
fig, ax = plt.subplots(figsize=(10, 9))
sc = ax.scatter(xs, ys, c=zz, s=8, cmap="turbo")
plt.colorbar(sc, ax=ax, label="z p10 per 50mm cell (mm)")
ax.set_aspect("equal"); ax.set_title("rc4 floor height map (z p10 per 50 mm cell)")
plt.savefig("scans/room_center_4/floor_height_map.png", dpi=110, bbox_inches="tight")
print("saved")
