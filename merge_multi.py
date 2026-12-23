#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
多片（不同位置）点云合并 → 基准坐标系：
  python merge_multi.py --base <dir> --add <dir>[=T.json][@trimYaw] ...
        [--voxel 8] [--out DIR] [--seeds 1,2,3]

  * --add 可带已算好的变换 json（=…，验证 p50<30mm 才直接用，否则重算）
  * @trimYaw 例如 @90 → 只用 |yaw|<=90 的原始样本（外扩扫场裁边）
  * 无变换的片现场 FPFH(40mm)+RANSAC 多 seed → ICP(50/20/12) 精修，取 <20mm 占比最高者
  * 输出 merged.ply（voxel 均值）+ 画廊 + transforms.json + 两两 NN 校验
"""
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from refine import load_npz, write_ply_xyz, render_gallery_xyz
from scan_low import to_xyz


def load_run(d, trim_yaw=None):
    """返回 (yaw, a100, d, c, pass, meta) 过滤 20<d<3500 与可选 yaw 裁剪"""
    yaw, a100, d_, c, p, meta = load_npz([d])
    m = (d_ > 20) & (d_ < 3500)
    if trim_yaw is not None:
        m &= np.abs(yaw) <= trim_yaw
    return yaw[m], a100[m], d_[m], c[m], p[m], meta


def cloud_from(d, trim_yaw=None, voxel=20.0):
    yaw, a100, d, c, p, meta = load_run(d, trim_yaw)
    X, Y, Z = to_xyz(yaw, a100 / 100.0, d)
    P = np.stack([X, Y, Z], 1)
    k = np.floor(P / voxel).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return P[idx]


def prep(P, v):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(P)
    pc = pc.voxel_down_sample(v)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 4, max_nn=30))
    return pc


def apply_T(P, T):
    return P @ T[:3, :3].T + T[:3, 3]


def nn_stats(A, B, eps=20.0):
    d = cKDTree(B).query(A, k=1, distance_upper_bound=eps * 10)[0]
    d = d[np.isfinite(d)]
    if not len(d):
        return dict(n=0, p50=float("inf"), lt20=0.0)
    return dict(n=len(d), p10=float(np.percentile(d, 10)), p50=float(np.median(d)),
                p90=float(np.percentile(d, 90)), lt20=float((d < eps).mean()))


def reg_to(src_pts, dst_pts, seeds=(1, 2, 3), feat_voxel=40.0, max_dist=50.0):
    """把 src 配准到 dst。返回 (best_T, best_lt20, 明细)"""
    pa, pb = prep(dst_pts, feat_voxel), prep(src_pts, feat_voxel)
    fa = o3d.pipelines.registration.compute_fpfh_feature(
        pa, o3d.geometry.KDTreeSearchParamHybrid(radius=feat_voxel * 4, max_nn=100))
    fb = o3d.pipelines.registration.compute_fpfh_feature(
        pb, o3d.geometry.KDTreeSearchParamHybrid(radius=feat_voxel * 4, max_nn=100))
    tree = cKDTree(dst_pts)
    best = None
    detail = []
    for sd in seeds:
        o3d.utility.random.seed(sd)
        r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            pb, pa, fb, fa, True, max_dist,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
            [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
             o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(max_dist)],
            o3d.pipelines.registration.RANSACConvergenceCriteria(200000, 0.999))
        T = r.transformation
        for dist in (max_dist, 20.0, 12.0):
            pc_b = o3d.geometry.PointCloud(); pc_b.points = o3d.utility.Vector3dVector(src_pts)
            pc_b.transform(T)
            rb = o3d.pipelines.registration.registration_icp(
                pc_b, pa, dist, np.eye(4),
                o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
            T = rb.transformation @ T
        s = nn_stats(apply_T(src_pts, T), dst_pts)
        detail.append((sd, r.fitness, s["p50"], s["lt20"]))
        print("    seed %d: RANSAC fit %.3f → ICP 后 p50 %.1f mm, <20mm %.1f%%" %
              (sd, r.fitness, s["p50"], 100 * s["lt20"]), flush=True)
        if best is None or s["lt20"] > best[1]:
            best = (T, s["lt20"])
    return best[0], best[1], detail


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--add", action="append", default=[],
                    help="dir[=T.json][@trimYaw]")
    ap.add_argument("--voxel", type=float, default=8.0)
    ap.add_argument("--seeds", default="1,2,3")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    seeds = tuple(int(x) for x in args.seeds.split(","))

    specs = []
    for a in args.add:
        tj = None; trim = None
        if "=" in a:
            a, tj = a.rsplit("=", 1)
        if "@" in a:
            a, t = a.rsplit("@", 1); trim = float(t)
        specs.append(dict(dir=a, tjson=tj, trim=trim))
    print("[merge] base=%s  adds=%s" % (args.base, specs), flush=True)

    # 20 mm 配准用云
    A = cloud_from(args.base, None, 20.0)
    print("[merge] cloud base %d pts" % len(A), flush=True)
    for sp in specs:
        sp["cloud"] = cloud_from(sp["dir"], sp["trim"], 20.0)
        print("[merge] cloud %s %d pts" % (sp["dir"], len(sp["cloud"])), flush=True)

    # 逐片求 T → base
    for sp in specs:
        T = None
        if sp["tjson"] and Path(sp["tjson"]).exists():
            T = np.array(json.load(open(sp["tjson"])))
            s = nn_stats(apply_T(sp["cloud"], T), A)
            print("[merge] %s 已有变换校验: p50 %.1f mm, <20mm %.1f%%" %
                  (sp["dir"], s["p50"], 100 * s["lt20"]), flush=True)
            if s["p50"] > 30:
                print("[merge] 已有变换不可靠 → 重算", flush=True); T = None
        if T is None:
            print("[merge] 配准 %s → base …" % sp["dir"], flush=True)
            T, lt, _ = reg_to(sp["cloud"], A, seeds)
            s = nn_stats(apply_T(sp["cloud"], T), A)
            print("[merge] %s 配准后: p50 %.1f mm, <20mm %.1f%%" %
                  (sp["dir"], s["p50"], 100 * s["lt20"]), flush=True)
        sp["T"] = T
        R = T[:3, :3]
        ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
        yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
        roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
        pitch = np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1)))
        print("[merge] %s 变换: 旋转 %.1f° (yaw %.1f pitch %.1f roll %.1f) 平移 (%.0f, %.0f, %.0f) mm" %
              (sp["dir"], ang, yaw, pitch, roll, *T[:3, 3]), flush=True)

    # 两两校验（registered add ↔ base, add ↔ add）
    reg_clouds = [("base", A)] + [(sp["dir"], apply_T(sp["cloud"], sp["T"])) for sp in specs]
    for i in range(len(reg_clouds)):
        for j in range(i + 1, len(reg_clouds)):
            na, Pa = reg_clouds[i]; nb, Pb = reg_clouds[j]
            sab = nn_stats(Pa, Pb); sba = nn_stats(Pb, Pa)
            print("[merge] 校验 %s ↔ %s: A→B p50 %.1f/<20mm %.1f%% | B→A p50 %.1f/<20mm %.1f%%" %
                  (na, nb, sab["p50"], 100 * sab["lt20"], sba["p50"], 100 * sba["lt20"]), flush=True)

    # 全分辨率样本 → 变换 → voxel 平均
    allP = []
    yaw0, a100, d, c, p, meta = load_run(args.base)
    X, Y, Z = to_xyz(yaw0, a100 / 100.0, d)
    allP.append(np.stack([X, Y, Z], 1))
    print("[merge] %s 样本 %d" % (args.base, len(allP[-1])), flush=True)
    for sp in specs:
        yaw0, a100, d, c, p, meta = load_run(sp["dir"], sp["trim"])
        X, Y, Z = to_xyz(yaw0, a100 / 100.0, d)
        P = apply_T(np.stack([X, Y, Z], 1), sp["T"])
        allP.append(P)
        print("[merge] %s 样本 %d" % (sp["dir"], len(P)), flush=True)
    P = np.vstack(allP)
    print("[merge] 合并样本 %d" % len(P), flush=True)

    vs = args.voxel
    k = np.floor(P / vs).astype(np.int64)
    key = k[:, 0] * 4_000_000_000 + k[:, 1] * 200_000 + k[:, 2]
    order = np.argsort(key, kind="stable")
    ks = key[order]; Ps = P[order]
    uniq, starts, cnt = np.unique(ks, return_index=True, return_counts=True)
    Q = np.add.reduceat(Ps, starts, axis=0) / cnt[:, None]
    print("[merge] 体素 %.0f mm → %d 点" % (vs, len(Q)), flush=True)

    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    dd = np.linalg.norm(Q, axis=1)
    n = write_ply_xyz(out / "merged.ply", Q[:, 0], Q[:, 1], Q[:, 2], dd)
    print("[merge] 写出 %s  %d 点" % (out / "merged.ply", n), flush=True)
    render_gallery_xyz(Q[:, 0], Q[:, 1], Q[:, 2], dd, out, prefix="merged")
    tjs = {"base": args.base,
           "adds": [{"dir": sp["dir"], "trim_yaw": sp["trim"],
                     "T": sp["T"].tolist()} for sp in specs]}
    json.dump(tjs, open(out / "transforms.json", "w"), indent=1)
    print("[merge] transforms.json 写出", flush=True)


if __name__ == "__main__":
    main()
