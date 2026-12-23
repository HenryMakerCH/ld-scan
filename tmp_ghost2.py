#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""重影诊断：两趟 yaw 范围、旋转偏差、时间均匀性"""
import sys
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else "scans/room_center_2/raw.npz"
z = np.load(path)
yaw = z["yaw"].astype(float); a100 = z["a100"].astype(np.int64); d = z["d"].astype(float); p = z["p"]
m = (d > 20) & (d < 3500)
for lab in (0, 1):
    s = m & (p == lab)
    y = yaw[s]
    print("pass%d: n=%d yaw span %.4f .. %.4f (range %.2f°)" % (lab, s.sum(), y.min(), y.max(), y.max() - y.min()))
    # yaw 随时间(index)均匀性：分 10 段看每段 yaw 变化
    q = np.array_split(y, 10)
    print("   每 1/10 段 yaw 增量:", [round(q[i][-1] - q[i][0], 1) for i in range(10)])

# 找两趟之间的最佳旋转偏移（0.25° 网格搜索）
a = a100[m] // 50 % 720
dd = d[m]
iy = np.floor((yaw[m] + 90) / 0.5).astype(int)
pp = p[m]
ok = (iy >= 0) & (iy < 360)
iy = iy[ok]; a = a[ok]; dd = dd[ok]; pp = pp[ok]

def cellmap(sel):
    kk = iy[sel] * 720 + a[sel]
    vals = {}
    for k, v in zip(kk, dd[sel]):
        vals.setdefault(k, []).append(v)
    return {k: np.median(v) for k, v in vals.items() if len(v) >= 2}

M0 = cellmap(pp == 0); M1 = cellmap(pp == 1)
print("cells with >=2 samples: pass1 %d pass2 %d" % (len(M0), len(M1)))

keys0 = np.array(list(M0.keys())); v0 = np.array([M0[k] for k in keys0])
i0 = keys0 // 720; a0 = keys0 % 720
best = (0, 0.0)
for shift in range(0, 720):
    # 把 pass1 的 cell 平移 shift 个仰角格（只评估重合的）
    k = i0 * 720 + (a0 + shift) % 720
    hit = np.array([k for k in []]); 
    idx = np.array([M1.get(kk, np.nan) for kk in k])
    sel = np.isfinite(idx)
    if sel.sum() < 1000: continue
    err = np.abs(idx[sel] - v0[sel])
    score = np.median(err)
    print("shift %3d: overlap %6d med|err| %6.1f" % (shift, sel.sum(), score))
