#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""诊断：union(灰) + 204827 新片(红) 叠加视图"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from merge_multi import cloud_from, apply_T

tj = json.load(open("scans/merge_rs_rc_rc5/transforms.json"))
U = [cloud_from(tj["base"], None, 20.0)]
for a in tj["adds"]:
    U.append(apply_T(cloud_from(a["dir"], a["trim_yaw"], 20.0), np.array(a["T"])))
U = np.vstack(U)
C = apply_T(cloud_from("scans/run_20261224_204827", 90, 20.0), np.array(json.load(open("scans/run_20261224_204827/to_rs.json"))))
rng = np.random.default_rng(0)
u = U[rng.choice(len(U), 60000, replace=False)]
c = C if len(C) <= 60000 else C[rng.choice(len(C), 60000, replace=False)]

fig = plt.figure(figsize=(18, 6))
for k, (elev, azim, tag) in enumerate([(25, -120, "front"), (85, -90, "top"), (0, -180, "side")]):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    ax.scatter(u[:, 0], u[:, 1], u[:, 2], s=0.3, c="0.6", alpha=0.35)
    ax.scatter(c[:, 0], c[:, 1], c[:, 2], s=0.5, c="r", alpha=0.6)
    ax.set_title("%s  gray=union red=204827" % tag)
    ax.view_init(elev=elev, azim=azim)
    ax.set_box_aspect([1, 1, 1])
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
plt.tight_layout()
plt.savefig("tmp/overlay_204827.png", dpi=90)
print("saved tmp/overlay_204827.png")
