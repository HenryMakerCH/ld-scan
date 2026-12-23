#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合并结果校验：各片变换后 天花板/主墙 平面一致性 + 两两 NN（20 mm 体素云）"""
import json
import sys
import numpy as np
from scipy.spatial import cKDTree

from analyze_cloud import ransac_planes
from merge_multi import cloud_from, apply_T

mdir = sys.argv[1] if len(sys.argv) > 1 else "scans/merge4_rs_rc1_rc5_run221018"
tj = json.load(open(mdir + "/transforms.json"))
parts = [(tj["base"].rstrip("/").split("/")[-1], cloud_from(tj["base"], None, 20.0))]
for a in tj["adds"]:
    parts.append((a["dir"].rstrip("/").split("/")[-1] + ("@%g" % a["trim_yaw"] if a["trim_yaw"] else ""),
                  apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"]))))

print("=== 平面（RANSAC tol 12） ===")
ceil, wall = {}, {}
for nm, P in parts:
    pl = ransac_planes(P, iters=400, tol=12.0, max_planes=8)
    hor = [(float(P[m][:, 2].mean()), m.sum(), n, m) for n, d, m in pl if abs(n[2]) > 0.9]
    ver = [(m.sum(), n, d) for n, d, m in pl if abs(n[2]) < 0.2]
    hor.sort(key=lambda x: -x[0])
    ver.sort(key=lambda x: -x[0])
    # 天花板：z 最高的水平面
    zc, cn, cnrm, cm = hor[0]
    nrm = cnrm if cnrm[2] > 0 else -cnrm
    off = float(np.median(P[cm] @ nrm))
    ceil[nm] = (nrm, off)
    # 主墙：方位接近 rs 主墙(-10°±20 或 170°±20) 的最大竖直面
    wsel = [(c, n, d) for c, n, d in ver if abs(((np.degrees(np.arctan2(n[1], n[0])) + 10.2 + 90) % 180) - 90) < 20]
    if wsel:
        c, n, d = wsel[0]
        if n[0] < 0:
            n, d = -n, -d
        wall[nm] = (n, float(d), int(c))
    print("%-24s 天花板 n=%6d 法向 (%.4f,%.4f,%.4f) 偏距 %+8.1f | 主墙 %s" %
          (nm, cn, nrm[0], nrm[1], nrm[2], off,
           ("%s 偏距 %+.1f (n=%d)" % (np.round(wall[nm][0][:2], 4), wall[nm][1], wall[nm][2])) if nm in wall else "—"))

ref = list(ceil)[0]
print("\n相对 %s：" % ref)
for nm in ceil:
    if nm == ref:
        continue
    a = np.degrees(np.arccos(np.clip(ceil[ref][0] @ ceil[nm][0], -1, 1)))
    print("  %-24s 天花板 法向夹角 %.2f° 偏距差 %+.1f mm" % (nm, a, ceil[nm][1] - ceil[ref][1]))
for nm in wall:
    if nm == ref or ref not in wall:
        continue
    print("  %-24s 主墙 偏距差 %+.1f mm" % (nm, wall[nm][1] - wall[ref][1]))

print("\n=== 两两 NN（20 mm 体素云） ===")
for i in range(len(parts)):
    for j in range(len(parts)):
        if i >= j:
            continue
        na, Pa = parts[i]; nb, Pb = parts[j]
        da = cKDTree(Pb).query(Pa, k=1, distance_upper_bound=200)[0]
        db = cKDTree(Pa).query(Pb, k=1, distance_upper_bound=200)[0]
        fa, fb = da[np.isfinite(da)], db[np.isfinite(db)]
        print("  %-22s ↔ %-22s  A→B p50 %5.1f (<20mm %4.1f%%) | B→A p50 %5.1f (<20mm %4.1f%%)" %
              (na, nb, np.median(fa), 100 * (fa < 20).mean(), np.median(fb), 100 * (fb < 20).mean()))
