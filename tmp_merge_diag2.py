#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三片合并诊断 v2：RANSAC 平面（天花板/主墙）法向与偏距一致性 + 重叠区 NN 分布"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.spatial import cKDTree

from merge_multi import cloud_from, apply_T
from analyze_cloud import ransac_planes

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
base = cloud_from(tj["base"], None, 20.0)
parts = [("rs", base)]
for a in tj["adds"]:
    parts.append((a["dir"].split("/")[-1], apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"]))))

print("=== 平面一致性（RANSAC tol 12mm） ===")
planes = {}
for nm, P in parts:
    pl = ransac_planes(P, iters=400, tol=12.0, max_planes=8)
    planes[nm] = pl
    print("\n--- %s (%d pts)" % (nm, len(P)))
    for n, dd, mask in sorted(pl, key=lambda x: -x[2].sum())[:8]:
        if n[2] < 0:
            n, dd = -n, -dd
        kind = "水平" if abs(n[2]) > 0.9 else ("竖直" if abs(n[2]) < 0.2 else "斜")
        az = np.degrees(np.arctan2(n[1], n[0]))
        po = P[mask]
        print("  %s n=%6d  法向 (%+.4f,%+.4f,%+.4f) 平面偏距 %+8.1f mm  方位 %+7.2f°  中心 (%+.0f,%+.0f,%+.0f)" %
              (kind, mask.sum(), n[0], n[1], n[2], dd, az if kind == "竖直" else 0, *po.mean(0)))

# 天花板对比
print("\n=== 天花板（最大 |nz|>0.9 平面）互比 ===")
ceil = {}
for nm, pl in planes.items():
    cand = [(mask.sum(), n, dd) for n, dd, mask in pl if abs(n[2]) > 0.9]
    if cand:
        cand.sort(key=lambda x: -x[0])
        _, n, dd = cand[0]
        if n[2] < 0:
            n, dd = -n, -dd
        ceil[nm] = (n, dd)
        print("  %-14s n=%6d 法向 (%.4f, %.4f, %.4f) 偏距 %.1f mm" % (nm, cand[0][0], n[0], n[1], n[2], dd))
ks = list(ceil)
for i in range(len(ks)):
    for j in range(i + 1, len(ks)):
        n1, d1 = ceil[ks[i]]; n2, d2 = ceil[ks[j]]
        ang = np.degrees(np.arccos(np.clip(n1 @ n2, -1, 1)))
        print("  %s vs %s: 法向夹角 %.2f°  偏距差 %.1f mm" % (ks[i], ks[j], ang, d1 - d2))

# 主墙对比（竖直面中点数最多）
print("\n=== 主墙（竖直最大平面）互比 ===")
wall = {}
for nm, pl in planes.items():
    cand = [(mask.sum(), n, dd) for n, dd, mask in pl if abs(n[2]) < 0.2]
    if cand:
        cand.sort(key=lambda x: -x[0])
        _, n, dd = cand[0]
        wall[nm] = (n, dd)
        print("  %-14s n=%6d 法向 (%.4f, %.4f, %.4f) 方位 %+.2f° 偏距 %+.1f mm" %
              (nm, cand[0][0], n[0], n[1], n[2], np.degrees(np.arctan2(n[1], n[0])), dd))
ks = list(wall)
for i in range(len(ks)):
    for j in range(i + 1, len(ks)):
        n1, d1 = wall[ks[i]]; n2, d2 = wall[ks[j]]
        ang = np.degrees(np.arccos(np.clip(abs(n1 @ n2), -1, 1)))
        print("  %s vs %s: 方位差 %.2f°  偏距差 %+.1f mm" % (ks[i], ks[j], ang, d1 - d2))

# 重叠区 NN（分档）
print("\n=== 重叠区 NN 距离 ===")
def nn(A, B, lim=300.0):
    d = cKDTree(B).query(A, k=1, distance_upper_bound=lim)[0]
    return d[np.isfinite(d)]
for i in range(len(parts)):
    for j in range(len(parts)):
        if i == j:
            continue
        na, Pa = parts[i]; nb, Pb = parts[j]
        d = nn(Pa, Pb)
        print("  %-14s → %-14s 命中 %.1f%%  p25 %.1f p50 %.1f p75 %.1f" %
              (na, nb, 100 * len(d) / len(Pa), *np.percentile(d, [25, 50, 75])))
