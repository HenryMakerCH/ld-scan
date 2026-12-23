#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三片合并重叠检查图：A=蓝 B'=绿 C'=橙"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from merge_test import cloud_from_dir
from merge3 import apply_T

A = cloud_from_dir("D:/hermes/ld-lidar/scans/run_slow10_2p", 20.0)
B = cloud_from_dir("scans/room_center", 20.0)
C = cloud_from_dir("scans/room_center_4", 20.0)
TB = np.array(json.load(open("scans/room_center/merge_reg/reg_transform.json")))
TC = np.load("tmp_best_CtoA.npy")
Bt = apply_T(B, TB); Ct = apply_T(C, TC)

fig = plt.figure(figsize=(17, 5.5))
for i, (ax1, ax2, ttl) in enumerate([(0, 1, "XY top"), (0, 2, "XZ front"), (1, 2, "YZ side")]):
    ax = fig.add_subplot(1, 3, i + 1)
    ax.scatter(A[:, ax1], A[:, ax2], s=1.2, c="tab:blue", alpha=.55, label="A rs")
    ax.scatter(Bt[:, ax1], Bt[:, ax2], s=1.2, c="tab:green", alpha=.45, label="B rc")
    ax.scatter(Ct[:, ax1], Ct[:, ax2], s=1.2, c="tab:red", alpha=.45, label="C rc4")
    ax.set_aspect("equal"); ax.set_title(ttl); ax.legend(fontsize=6, markerscale=4)
plt.tight_layout(); plt.savefig("scans/room_center_4/merge3_check_overlay.png", dpi=105, bbox_inches="tight")
print("saved")
