#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fine_voxel.ply 的 yaw 分布检查：找「周期末端」高度跳变"""
import numpy as np
import open3d as o3d

p = o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply")
P = np.asarray(p.points)
print("pts", len(P), "z range", P[:, 2].min().round(), P[:, 2].max().round())
yaw = -np.degrees(np.arctan2(P[:, 1], P[:, 0]))     # 反推 yaw
r = np.hypot(P[:, 0], P[:, 1])
print("yaw range %.1f .. %.1f" % (yaw.min(), yaw.max()))
print("\nyaw 段: n, z p5/p50/p95, 最大 z-min z 范围")
for lo in range(-90, 90, 5):
    s = (yaw >= lo) & (yaw < lo + 5) & (r > 100)
    if s.sum() > 100:
        z = P[s, 2]
        print(" %+4d..%+4d  n=%6d  z %5.0f/%5.0f/%5.0f  min %5.0f max %5.0f" %
              (lo, lo + 5, s.sum(), *np.percentile(z, [5, 50, 95]), z.min(), z.max()))
