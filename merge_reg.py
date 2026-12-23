#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
两个不同位置的 run 的「真正配准」测试：FPFH 特征 + RANSAC 全局配准 → ICP 精修 → 合并输出。
（前提：两片点云有空间重叠、几何足够独特；同位置/同零位时根本不需要这一步。）

用法: python merge_reg.py A B [--voxel 20] [--feat-voxel 40] [--out DIR]
"""
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from merge_test import cloud_from_dir, overlap_frac
from refine import write_ply_xyz, render_gallery_xyz


def prep(P, v):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(P)
    pc = pc.voxel_down_sample(v)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 4, max_nn=30))
    return pc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a"); ap.add_argument("b")
    ap.add_argument("--voxel", type=float, default=20.0)
    ap.add_argument("--feat-voxel", type=float, default=40.0)
    ap.add_argument("--max-dist", type=float, default=30.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    A = cloud_from_dir(args.a, args.voxel)
    B = cloud_from_dir(args.b, args.voxel)
    pa, pb = prep(A, args.feat_voxel), prep(B, args.feat_voxel)
    fa = o3d.pipelines.registration.compute_fpfh_feature(
        pa, o3d.geometry.KDTreeSearchParamHybrid(radius=args.feat_voxel * 4, max_nn=100))
    fb = o3d.pipelines.registration.compute_fpfh_feature(
        pb, o3d.geometry.KDTreeSearchParamHybrid(radius=args.feat_voxel * 4, max_nn=100))
    r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pb, pa, fb, fa, True, args.max_dist,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(args.max_dist)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(400000, 0.999))
    print(f"[reg] RANSAC: fitness {r.fitness:.3f} rmse {r.inlier_rmse:.1f} mm")

    # ICP 精修（点到面，多尺度）
    T = r.transformation
    for dist in (args.max_dist, 15.0, 8.0):
        pc_b = o3d.geometry.PointCloud(); pc_b.points = o3d.utility.Vector3dVector(B)
        pc_b.transform(T)
        rb = o3d.pipelines.registration.registration_icp(
            pc_b, pa, dist, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50))
        T = rb.transformation @ T
        print(f"[reg] ICP(dist={dist:.0f}): fitness {rb.fitness:.3f} rmse {rb.inlier_rmse:.1f} mm")

    Bt = (B @ T[:3, :3].T) + T[:3, 3]
    print(f"[reg] ICP 后交集: B 有 A 邻 {overlap_frac(Bt, A, args.voxel):.1%} , "
          f"A 有 B 邻 {overlap_frac(A, Bt, args.voxel):.1%}")
    R = T[:3, :3]
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    print(f"[reg] 变换: 旋转 {ang:.1f}°  平移 ({T[0,3]:+.0f}, {T[1,3]:+.0f}, {T[2,3]:+.0f}) mm")

    if args.out:
        out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
        M = np.vstack([A, Bt])
        dd = np.linalg.norm(M, axis=1)
        n = write_ply_xyz(out / "merged_registered.ply", M[:, 0], M[:, 1], M[:, 2], dd)
        print(f"[reg] 合并写出 {out/'merged_registered.ply'} {n} 点")
        render_gallery_xyz(M[:, 0], M[:, 1], M[:, 2], dd, out, prefix="merged")
        json.dump(T.tolist(), open(out / "reg_transform.json", "w"))
        print(f"[reg] 变换写到 {out/'reg_transform.json'}")


if __name__ == "__main__":
    main()
