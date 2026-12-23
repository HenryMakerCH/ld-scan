#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
两个 run 的点云合并可行性测试：
 1. 各自 voxel 下采样（默认 20 mm）后算「交集占比」（某点 20 mm 内是否有对方点）
 2. 如果同一坐标系下占比低 → 绕 Z 轴做角度搜索（0.5°/5°）+ optional ICP 看能否对上
用法: python merge_test.py A B [--voxel 20]
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from refine import load_npz, write_ply_xyz
from scan_low import to_xyz


def cloud_from_dir(d, voxel=20.0):
    yaw, a100, d_, c, p, meta = load_npz([d])
    m = (d_ > 20) & (d_ < 3500)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d_[m])
    P = np.stack([X, Y, Z], 1)
    # 体素下采样（网格化去重）
    k = np.floor(P / voxel).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return P[idx]


def overlap_frac(A, B, eps=20.0):
    """A 中多少比例的点在 B 里能找到 ≤eps 的邻居"""
    t = cKDTree(B)
    dd, _ = t.query(A, k=1, distance_upper_bound=eps)
    return float(np.isfinite(dd).mean())


def rotz(deg, P):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return P @ R.T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a"); ap.add_argument("b")
    ap.add_argument("--voxel", type=float, default=20.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    A = cloud_from_dir(args.a, args.voxel)
    B = cloud_from_dir(args.b, args.voxel)
    print(f"[merge] A={args.a}: {len(A)} 点 ({args.voxel:.0f} mm 体素)")
    print(f"[merge] B={args.b}: {len(B)} 点")
    print(f"[merge] 当前位置（未配准）交集: A 有 B 邻 {overlap_frac(A,B,args.voxel):.1%}, "
          f"B 有 A 邻 {overlap_frac(B,A,args.voxel):.1%}")

    # yaw 搜索（粗 5°，再细 0.5°）
    best = (-1, 0.0)
    for ang in np.arange(-180, 180, 5.0):
        f = overlap_frac(A, rotz(ang, B), args.voxel)
        if f > best[0]:
            best = (f, ang)
    print(f"[merge] 粗搜索最优 yaw={best[1]:+.1f}° 交集={best[0]:.1%}")
    b2 = best[1]
    for ang in np.arange(b2 - 4, b2 + 4.01, 0.5):
        f = overlap_frac(A, rotz(ang, B), args.voxel)
        if f > best[0]:
            best = (f, ang)
    print(f"[merge] 细搜索最优 yaw={best[1]:+.2f}° 交集={best[0]:.1%}")

    # ICP（open3d，点到面/点对点）从最优 yaw 出发再试
    try:
        import open3d as o3d
        pa = o3d.geometry.PointCloud(); pa.points = o3d.utility.Vector3dVector(A)
        pb = o3d.geometry.PointCloud(); pb.points = o3d.utility.Vector3dVector(rotz(best[1], B))
        reg = o3d.pipelines.registration.registration_icp(
            pb, pa, 40.0, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        print(f"[merge] ICP fitness={reg.fitness:.3f} rmse={reg.inlier_rmse:.1f} mm")
        Bt = np.asarray(pb.transform(reg.transformation).points)
        print(f"[merge] ICP 后交集: B 有 A 邻 {overlap_frac(Bt, A, args.voxel):.1%}")
        B = Bt
        T = reg.transformation
    except Exception as e:
        print("[merge] ICP 跳过:", e)
        B = rotz(best[1], B)
        T = None

    if args.out:
        out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
        M = np.vstack([A, B])
        dd = np.linalg.norm(M, axis=1)
        n = write_ply_xyz(out / "merged_test.ply", M[:, 0], M[:, 1], M[:, 2], dd)
        print(f"[merge] 合并写出 {out/'merged_test.ply'}  {n} 点")
        if T is not None:
            np.save(out / "icp_transform.npy", T)
        print("[merge] 注：此合并仅用于检验；如需可靠合并要做真正配准（同零位/固定设备最省事）")


if __name__ == "__main__":
    main()
