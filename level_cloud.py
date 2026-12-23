#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
校直（leveling）：把点云/网格旋到「水平 = Z 轴、主墙 = X 轴」的规范坐标系。
用天花板平面（法向最接近 ±Z 的大平面）求倾斜角，用最大竖直墙求方位角，可选按水平面归零。

用法: python level_cloud.py scans/run_slow10_2p [--voxel 8] [--ceiling-min-z 500] [--z-zero-floor]
"""
import argparse
import json
from pathlib import Path

import numpy as np

from analyze_cloud import ransac_planes
from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz


def rot_axis_angle(axis, ang):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    c, s = np.cos(ang), np.sin(ang)
    x, y, z = a
    return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                     [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                     [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--voxel", type=float, default=8.0)
    ap.add_argument("--ceiling-min-z", type=float, default=500.0)
    ap.add_argument("--z-zero-floor", action="store_true", help="用下面的水平面把 z 归零")
    ap.add_argument("--out-dir", default="")
    args = ap.parse_args()

    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    m = (d > 20) & (d < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], 1)

    planes = ransac_planes(P, iters=300, tol=12.0, max_planes=8)
    # 天花板：|nz| 最大且中心 z 高
    cand = []
    for k, (n, dd, mask) in enumerate(planes):
        zc = P[mask][:, 2].mean()
        if abs(n[2]) > 0.9 and zc > args.ceiling_min_z:
            cand.append((mask.sum(), n, zc))
    if not cand:
        raise SystemExit("没找到天花板平面")
    cand.sort(key=lambda x: -x[0])
    _, n_c, zc = cand[0]
    n_up = n_c if n_c[2] > 0 else -n_c          # 朝上的法向
    ang = np.arccos(np.clip(n_up @ [0, 0, 1.0], -1, 1))
    axis = np.cross(n_up, [0, 0, 1.0])
    if np.linalg.norm(axis) < 1e-9:
        R1 = np.eye(3)
    else:
        R1 = rot_axis_angle(axis, ang)
    print(f"[level] 天花板: {cand[0][0]} 点, z={zc:.1f}, 法向 ({n_c[0]:+.4f} {n_c[1]:+.4f} {n_c[2]:+.4f})")
    print(f"[level] 第一刀：倾斜 {np.degrees(ang):.2f}°（轴 {axis/np.linalg.norm(axis) if np.linalg.norm(axis)>1e-9 else [0,0,0]}）")
    P1 = P @ R1.T

    # 主竖直墙（|nz| 小、点数最多）
    walls = [(mask.sum(), n) for n, dd, mask in planes if abs(n[2]) < 0.2]
    walls.sort(key=lambda x: -x[0])
    yaw_corr_deg = 0.0
    if walls:
        nw = walls[0][1] @ R1.T
        phi = np.degrees(np.arctan2(nw[1], nw[0]))          # 墙法向方位角
        yaw_corr_deg = -phi
        R2 = rot_axis_angle([0, 0, 1.0], np.radians(yaw_corr_deg))
        print(f"[level] 第二刀：主墙法向方位角 {phi:.2f}° → 绕 Z 转 {yaw_corr_deg:+.2f}° 对齐 X 轴（{walls[0][0]} 点）")
        P1 = P1 @ R2.T
        R = R2 @ R1
    else:
        R = R1

    # 归零：找水平面（≈z 常量）里最大的、低于 0 的那个 → 地面
    zcorr = 0.0
    if args.z_zero_floor:
        # 用变换后再算一遍水平面
        nzmin = np.percentile(P1[:, 2], 2)
        low = P1[P1[:, 2] < np.percentile(P1[:, 2], 15)]
        zfloor = float(np.median(low[:, 2]))
        zcorr = -zfloor
    P2 = P1 + [0, 0, zcorr]

    # 验证：旋转后天花板法向应≈Z
    n_up2 = n_up @ R.T
    print(f"[level] 校直后天花板法向: ({n_up2[0]:+.5f} {n_up2[1]:+.5f} {n_up2[2]:+.5f}), z 平移 {zcorr:+.1f} mm")

    # 输出体素点云
    import open3d as o3d
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(P2)
    pc = pc.voxel_down_sample(args.voxel)
    Q = np.asarray(pc.points)
    D = np.linalg.norm(Q, axis=1)
    out = Path(args.out_dir) if args.out_dir else Path(args.inputs[0]).resolve() / "leveled"
    out.mkdir(parents=True, exist_ok=True)
    n = write_ply_xyz(out / "fine_leveled.ply", Q[:, 0], Q[:, 1], Q[:, 2], D)
    print(f"[level] 输出 {out/'fine_leveled.ply'}  {n} 点")
    render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], D, out, prefix="leveled")
    json.dump(dict(R=R.tolist(), tilt_corr_deg=float(np.degrees(ang)), yaw_corr_deg=yaw_corr_deg,
                   z_corr=zcorr), open(out / "level_transform.json", "w"), indent=1)
    print(f"[level] 变换写到 {out/'level_transform.json'}")


if __name__ == "__main__":
    main()
