#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面残差检查 + 最低数十层导出"""
import numpy as np
import open3d as o3d

P = np.asarray(o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply").points)
z = P[:, 2]
fl = z < -600
Q = P[fl]
m = np.ones(len(Q), bool)
for tol in (80, 40, 25):
    c0 = Q[m].mean(0); u, s, vt = np.linalg.svd(Q[m] - c0, full_matrices=False); n = vt[2]
    if n[2] < 0: n = -n
    m = np.abs((Q - c0) @ n) < tol
res = (Q - c0) @ n
print("floor pts %d, plane inlier %d, normal (%.4f %.4f %.4f) tilt %.2f°" %
      (len(Q), m.sum(), *n, np.degrees(np.arccos(n[2]))))
print("res p1/5/25/50/75/95/99:", np.round(np.percentile(res[m], [1, 5, 25, 50, 75, 95, 99]), 1))
print("res std %.2f" % res[m].std())
h, e = np.histogram(res[m], bins=40, range=(-25, 25))
print("残差直方图（-25..25 mm, 1.25mm bin）:")
for i in range(0, 40, 2):
    print("  %+6.1f : %s %d" % (e[i], "#" * int(h[i] / 40), h[i]))

# 导出最低 40 层（z < zmin+40*8）
zmin = np.floor(z.min() / 8) * 8
cut = zmin + 40 * 8
s = z < cut
Qp = P[s]
pc = o3d.geometry.PointCloud(); pc.points = o3d.utility.Vector3dVector(Qp)
o3d.io.write_point_cloud("scans/room_center_4/lowest40layers.ply", pc)
print("导出 lowest40layers.ply: z < %.0f, %d pts" % (cut, s.sum()))
