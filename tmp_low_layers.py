#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fine_voxel 最底部的「层」：z 直方图细分 + 每层空间位置"""
import numpy as np
import open3d as o3d

p = o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply")
P = np.asarray(p.points)
z = P[:, 2]
print("n=%d  z min %.0f max %.0f" % (len(P), z.min(), z.max()))

# 底部 z 直方图 4 mm bin
zmin = z.min()
bins = np.arange(zmin - 1, zmin + 200, 4.0)
h, edges = np.histogram(z, bins=bins)
print("\n底部 z 直方图 (4mm bin):")
for i in range(0, min(len(h), 60)):
    if h[i] > 0:
        print("  z %+6.0f .. %+6.0f : %6d" % (edges[i], edges[i + 1], h[i]))

# 聚成「层」：连续非空 bin
layers = []
inl = False
for i in range(len(h)):
    if h[i] > 0 and not inl:
        s = i; inl = True
    elif h[i] == 0 and inl:
        layers.append((edges[s], edges[i])); inl = False
if inl: layers.append((edges[s], edges[-1]))
print("\n连续层数:", len(layers))
for k, (a, b) in enumerate(layers[:30]):
    sel = (z >= a) & (z < b)
    Q = P[sel]
    r = np.hypot(Q[:, 0], Q[:, 1])
    az = np.degrees(np.arctan2(Q[:, 1], Q[:, 0]))
    print("层%2d z %+6.0f..%+6.0f n=%5d  r p10/50/90 %.0f/%.0f/%.0f  az p10/50/90 %.0f/%.0f/%.0f" %
          (k, a, b, sel.sum(), *np.percentile(r, [10, 50, 90]), *np.percentile(az, [10, 50, 90])))
