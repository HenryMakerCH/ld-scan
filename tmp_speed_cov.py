#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""扫描速度 ↔ 覆盖率：把 rc5 的样本随机抽稀（模拟提高云台速度 / 减少趟数）后统计 0.25°×0.5° 覆盖率"""
import numpy as np
from refine import load_npz

yaw, a100, d, c, p, meta = load_npz(["scans/room_center_5"])
m = (d > 20) & (d < 3500) & (np.abs(yaw) <= 90)
Y = yaw[m]; A = (a100[m] // 50) % 720; P = p[m]
print("samples trimmed ±90:", len(Y), "across passes:", np.unique(P, return_counts=True))

iy = np.floor((Y + 90) / 0.25).astype(int)
ok = (iy >= 0) & (iy < 720)
iy = iy[ok]; A = A[ok]; P = P[ok]
print("cell index range ok:", ok.mean())


def cov(sel):
    k = iy[sel] * 720 + A[sel]
    u = np.unique(k)
    return u.size / (720 * 720)


rng = np.random.default_rng(0)
print("\nkeep  总样本    pass1覆盖  pass2覆盖  合并覆盖  等效速度(步/s)  等效耗时(180°/2趟)")
base = cov(np.ones(len(iy), bool))
for f in (1.0, 0.875, 0.75, 0.625, 0.5, 0.375, 0.25, 0.125):
    keep = rng.random(len(iy)) < f
    s1 = keep & (P == 0); s2 = keep & (P == 1)
    c1 = cov(s1); c2 = cov(s2); cb = cov(s1 | s2)
    # 速度倍数 = 1/f ：帧数按比例下降
    print("%.3f %8d   %6.1f%%   %6.1f%%   %6.1f%%      %5.1f          %5.0f s" %
          (f, keep.sum(), 100 * c1, 100 * c2, 100 * cb, 10 / f, 2 * 90 / ((10 / f) * 0.1125)))
print("baseline f=1 合并覆盖 %.1f%%" % (100 * base))

# 单趟（只有 pass1）不同抽稀
print("\n单趟（只用 pass1）:")
for f in (1.0, 0.75, 0.5, 0.375, 0.25):
    s1 = (P == 0) & (rng.random(len(iy)) < f)
    print("  keep %.3f 覆盖 %5.1f%%  等效速度 %5.1f 步/s  180° 耗时 %4.0f s" %
          (f, 100 * cov(s1), 10 / f, 90 / ((10 / f) * 0.1125)))
