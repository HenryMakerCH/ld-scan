#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
三片不同位置点云合并（run_slow10_2p + room_center + room_center_4）：
  1) room_center → run_slow10_2p 用已算好的 reg_transform.json（merge_reg.py 产物），
     若缺失则现场重算（FPFH+RANSAC+ICP）。
  2) room_center_4 → run_slow10_2p 现场 FPFH+RANSAC+ICP。
  3) 三片原始样本全部变换到 run_slow10_2p 坐标系 → 8 mm 体素均值 → 合并 PLY + 画廊
  4) 验证：两两 NN 距离分位数 + 重叠区两两差 + 顶面法向一致性
用法: python merge3.py --out scans/room_center_4/merge3
"""
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz
from merge_test import cloud_from_dir, overlap_frac


def prep(P, v):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(P)
    pc = pc.voxel_down_sample(v)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 4, max_nn=30))
    return pc


def reg(src_pts, dst_pts, feat_voxel=40.0, max_dist=30.0, rng_seed=0):
    """把 src 配准到 dst（FPFH RANSAC + ICP 多尺度）。返回 4x4 T：src → dst"""
    pa, pb = prep(dst_pts, feat_voxel), prep(src_pts, feat_voxel)
    fa = o3d.pipelines.registration.compute_fpfh_feature(
        pa, o3d.geometry.KDTreeSearchParamHybrid(radius=feat_voxel * 4, max_nn=100))
    fb = o3d.pipelines.registration.compute_fpfh_feature(
        pb, o3d.geometry.KDTreeSearchParamHybrid(radius=feat_voxel * 4, max_nn=100))
    o3d.utility.random.seed(rng_seed)
    r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pb, pa, fb, fa, True, max_dist,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(max_dist)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(400000, 0.999))
    print("[reg] RANSAC fitness %.3f rmse %.1f" % (r.fitness, r.inlier_rmse))
    T = r.transformation
    for dist in (max_dist, 15.0):
        pc_b = o3d.geometry.PointCloud(); pc_b.points = o3d.utility.Vector3dVector(src_pts)
        pc_b.transform(T)
        rb = o3d.pipelines.registration.registration_icp(
            pc_b, pa, dist, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50))
        T = rb.transformation @ T
        print("[reg] ICP(dist=%.0f) fitness %.3f rmse %.1f" % (dist, rb.fitness, rb.inlier_rmse))
    return T


def apply_T(P, T):
    return P @ T[:3, :3].T + T[:3, 3]


def nn_stats(A, B, eps=20.0):
    d = cKDTree(B).query(A, k=1, distance_upper_bound=eps * 5)[0]
    d = d[np.isfinite(d)]
    return dict(n=len(d), p10=float(np.percentile(d, 10)), p50=float(np.median(d)),
                p90=float(np.percentile(d, 90)), lt20=float((d < eps).mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rs", default="D:/hermes/ld-lidar/scans/run_slow10_2p")
    ap.add_argument("--rc", default="scans/room_center")
    ap.add_argument("--rc4", default="scans/room_center_4")
    ap.add_argument("--rc-rc4-json", default="scans/room_center/merge_reg/reg_transform.json")
    ap.add_argument("--voxel", type=float, default=8.0)
    ap.add_argument("--out", default="scans/room_center_4/merge3")
    args = ap.parse_args()

    # --- 20 mm 城市云，用于配准
    A = cloud_from_dir(args.rs, 20.0)
    B = cloud_from_dir(args.rc, 20.0)
    C = cloud_from_dir(args.rc4, 20.0)
    print("[merge3] cloud A(rs) %d  B(rc) %d  C(rc4) %d" % (len(A), len(B), len(C)))

    # B→A：用已有变换，验证一下交集
    tfile = Path(args.rc_rc4_json)
    T_ba = np.array(json.load(open(tfile))) if tfile.exists() else None
    if T_ba is not None:
        Bt = apply_T(B, T_ba)
        s = nn_stats(Bt, A); print("[merge3] 已有 T_B→A 校验: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
    if T_ba is None or s["p50"] > 30:
        print("[merge3] 重算 B→A 配准")
        T_ba = reg(B, A)

    # C→A：现场配准
    print("[merge3] 配准 C(rc4) → A(rs) …")
    T_ca = reg(C, A)
    Ct = apply_T(C, T_ca)
    s = nn_stats(Ct, A); print("[merge3] C→A 校验: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
    Bt = apply_T(B, T_ba)
    s = nn_stats(Ct, Bt); print("[merge3] C→B' 校验: p50 %.1f mm, <20mm %.1f%%" % (s["p50"], 100 * s["lt20"]))
    for nm, T in (("B→A", T_ba), ("C→A", T_ca)):
        R = T[:3, :3]; ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
        yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0])); roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
        pitch = np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1)))
        print("[merge3] %s: 旋转 %.1f° (yaw %.1f pitch %.1f roll %.1f) 平移 (%.0f, %.0f, %.0f) mm" %
              (nm, ang, yaw, pitch, roll, *T[:3, 3]))

    # --- 全分辨率样本 → 变换 → 8 mm 体素平均
    allP = []
    for path, T in ((args.rs, np.eye(4)), (args.rc, T_ba), (args.rc4, T_ca)):
        yaw, a100, d, c, p, meta = load_npz([path])
        m = (d > 20) & (d < 3500)
        X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
        P = np.stack([X, Y, Z], 1)
        P = apply_T(P, T)
        allP.append(P)
        print("[merge3] %s 样本 %d" % (path, len(P)))
    P = np.vstack(allP)
    print("[merge3] 合并样本 %d" % len(P))

    vs = args.voxel
    k = np.floor(P / vs).astype(np.int64)
    # 体素平均
    key = k[:, 0] * 4_000_000_000 + k[:, 1] * 200_000 + k[:, 2]
    order = np.argsort(key, kind="stable")
    ks = key[order]; Ps = P[order]
    uniq, starts, cnt = np.unique(ks, return_index=True, return_counts=True)
    sums = np.add.reduceat(Ps, starts, axis=0)
    Q = sums / cnt[:, None]
    print("[merge3] 体素 %.0f mm → %d 点" % (vs, len(Q)))

    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    dd = np.linalg.norm(Q, axis=1)
    n = write_ply_xyz(out / "merged3.ply", Q[:, 0], Q[:, 1], Q[:, 2], dd)
    print("[merge3] 写出 %s  %d 点" % (out / "merged3.ply", n))
    render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], dd, out, prefix="merged3")
    json.dump({"T_B_to_A": T_ba.tolist(), "T_C_to_A": T_ca.tolist()},
              open(out / "transforms.json", "w"), indent=1)
    print("[merge3] transforms.json 写出")


if __name__ == "__main__":
    main()
