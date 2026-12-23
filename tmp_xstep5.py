#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面残差空间图：看 x=0 台阶的形状"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from refine import load_npz
from scan_low import to_xyz

yaw, a100, d, c, p, meta = load_npz(["scans/room_center_4"])
m = (d > 20) & (d < 3500)
X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
sel = Z < -600
Q = np.stack([X[sel], Y[sel], Z[sel]], 1)
mm = np.ones(len(Q), bool)
for tol in (100, 50, 25):
    c0 = Q[mm].mean(0); _, _, vt = np.linalg.svd(Q[mm] - c0, full_matrices=False); n = vt[2]
    if n[2] < 0: n = -n
    res = (Q - c0) @ n
    mm = np.abs(res) < tol
print("inlier", mm.sum(), "of", len(Q))
fig, axs = plt.subplots(1, 2, figsize=(15, 7))
ax = axs[0]
s = ax.scatter(Q[mm][:, 0], Q[mm][:, 1], c=res[mm], s=2, cmap="coolwarm", vmin=-20, vmax=20)
plt.colorbar(s, ax=ax, label="residual mm")
ax.axvline(0, color="k", lw=1.5); ax.set_aspect("equal"); ax.set_title("floor residual (x=0 线黑)")
# 剖面
ax = axs[1]
for lo in range(-1500, 1500, 50):
    s2 = mm & (Q[:, 0] >= lo) & (Q[:, 0] < lo + 50)
    if s2.sum() > 20:
        pass
xs = np.arange(-1500, 1500, 50)
med = [np.median(res[mm & (Q[:, 0] >= x) & (Q[:, 0] < x + 50)]) if (mm & (Q[:, 0] >= x) & (Q[:, 0] < x + 50)).sum() > 20 else np.nan for x in xs]
ax.plot(xs, med, "o-"); ax.axvline(0, color="r"); ax.set_xlabel("x mm"); ax.set_ylabel("floor residual med mm"); ax.set_title("residual vs x")
plt.tight_layout(); plt.savefig("scans/room_center_4/floor_resid_xstep.png", dpi=110, bbox_inches="tight")
print("saved")
