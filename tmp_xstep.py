#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检查 x=0 线左右是否有高差（地面残差按 x 分箱）"""
import numpy as np
import open3d as o3d

P = np.asarray(o3d.io.read_point_cloud("scans/room_center_4/fine_voxel.ply").points)
z = P[:, 2]

# 地面
fl = z < -600
Q = P[fl]
c0 = Q.mean(0); u, s, vt = np.linalg.svd(Q - c0, full_matrices=False); n = vt[2]
if n[2] < 0: n = -n
res = (Q - c0) @ n
print("floor normal (%.4f %.4f %.4f) tilt %.2f°" % (*n, np.degrees(np.arccos(n[2]))))

print("\n按 x 分箱（100 mm）看地面残差:")
for lo in range(-1500, 1600, 100):
    s = (Q[:, 0] >= lo) & (Q[:, 0] < lo + 100)
    if s.sum() > 30:
        print("  x %+5d..%+5d n=%5d  res med %+6.1f  p25 %+6.1f  p75 %+6.1f" %
              (lo, lo + 100, s.sum(), np.median(res[s]), *np.percentile(res[s], [25, 75])))

print("\n细看 x=-200..+200（50mm）:")
for lo in range(-200, 200, 50):
    s = (Q[:, 0] >= lo) & (Q[:, 0] < lo + 50)
    if s.sum() > 15:
        print("  x %+5d..%+5d n=%5d  res med %+6.1f" % (lo, lo + 50, s.sum(), np.median(res[s])))

# 其它表面：按 x 分箱看中位残差到全局拟合面不行（多面），只按 z 段分开
for zlo, zhi, nm in [(-500, 200, "中层"), (2100, 2450, "天花板/上部")]:
    sel = (z >= zlo) & (z < zhi)
    Q2 = P[sel]
    c2 = Q2.mean(0); _, _, vt2 = np.linalg.svd(Q2 - c2, full_matrices=False); n2 = vt2[2]
    if n2[2] < 0: n2 = -n2
    r2 = (Q2 - c2) @ n2
    print("\n%s: n=%d 按 x 分箱 res med:" % (nm, len(Q2)))
    for lo in range(-1500, 1600, 250):
        s = (Q2[:, 0] >= lo) & (Q2[:, 0] < lo + 250)
        if s.sum() > 200:
            print("  x %+5d..%+5d n=%5d res med %+7.1f" % (lo, lo + 250, s.sum(), np.median(r2[s])))
