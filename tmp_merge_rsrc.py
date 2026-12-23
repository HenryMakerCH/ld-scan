#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 run_slow10_2p + room_center（已有配准 T）合并 → 8mm 体素均值 → PLY + 画廊"""
import json
from pathlib import Path
import numpy as np

from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz


def load_xyz(path):
    yaw, a100, d, c, p, meta = load_npz([path])
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    return np.stack([X, Y, Z], 1)


T = np.array(json.load(open("scans/room_center/merge_reg/reg_transform.json")))
A = load_xyz("D:/hermes/ld-lidar/scans/run_slow10_2p")
B = load_xyz("scans/room_center") @ T[:3, :3].T + T[:3, 3]
P = np.vstack([A, B])
print("samples", len(P))

vs = 8.0
k = np.floor(P / vs).astype(np.int64)
key = k[:, 0] * 4_000_000_000 + k[:, 1] * 200_000 + k[:, 2]
order = np.argsort(key, kind="stable")
ks = key[order]; Ps = P[order]
uniq, starts, cnt = np.unique(ks, return_index=True, return_counts=True)
Q = np.add.reduceat(Ps, starts, axis=0) / cnt[:, None]
print("voxel 8mm ->", len(Q), "pts")

out = Path("scans/room_center/merge_reg")
dd = np.linalg.norm(Q, axis=1)
n = write_ply_xyz(out / "merged_rs_rc_voxel8.ply", Q[:, 0], Q[:, 1], Q[:, 2], dd)
print("wrote", n, "->", out / "merged_rs_rc_voxel8.ply")
render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], dd, out, prefix="merged_rs_rc")
print("gallery ok")
