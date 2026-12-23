#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
open3d 重建：点云 → 法向估计 → Poisson 曲面重建 → 去低密度顶点 → 去小块 → 简化 → mesh。
输出 mesh_poisson.ply / .obj / .stl + 预览图。

用法: python mesh_o3d.py scans/run_sweep_8p scans/run_sweep_16p scans/run_multi --voxel 5 --depth 9
"""
import argparse
import time
from pathlib import Path

import numpy as np
from refine import load_npz
from scan_low import to_xyz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--voxel", type=float, default=5.0, help="下采样体素 mm")
    ap.add_argument("--depth", type=int, default=9, help="Poisson 八叉树深度")
    ap.add_argument("--max-range", type=float, default=3500.0)
    ap.add_argument("--out-dir", default="")
    ap.add_argument("--target-tris", type=int, default=120000)
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()
    t0 = time.time()

    import open3d as o3d
    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    m = (d > 20) & (d < args.max_range)
    X, Y, Z = to_xyz(yaw[m], a100[m] / 100.0, d[m])
    P = np.stack([X, Y, Z], axis=1).astype(np.float64)
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(P)
    print(f"[o3d] 原始 {len(P)} 点 → voxel {args.voxel} mm 下采样…")
    pc = pc.voxel_down_sample(args.voxel)
    print(f"[o3d] 下采样后 {len(pc.points)} 点")

    pc.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    pc.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=args.voxel * 4, max_nn=30))
    pc.orient_normals_consistent_tangent_plane(20)
    print(f"[o3d] 法向估计完成 ({len(pc.points)} 点) t={time.time()-t0:.1f}s")

    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=args.depth, scale=1.1, linear_fit=False)
    print(f"[o3d] Poisson: {len(mesh.vertices)} 顶点 / {len(mesh.triangles)} 面  t={time.time()-t0:.1f}s")

    # 去掉低密度顶点（泊松边缘会鼓出大泡）
    dens = np.asarray(densities)
    keep = dens > np.quantile(dens, 0.05)
    mesh.remove_vertices_by_mask(~keep)
    print(f"[o3d] 去低密度后 {len(mesh.vertices)} 顶点 / {len(mesh.triangles)} 面")

    # 去碎片：只保留最大连通块
    tri_clusters, cluster_n_tri, _ = mesh.cluster_connected_triangles()
    tri_clusters = np.asarray(tri_clusters)
    cluster_n_tri = np.asarray(cluster_n_tri)
    keep_cluster = cluster_n_tri.argmax()
    mesh.remove_triangles_by_mask(tri_clusters != keep_cluster)
    mesh.remove_unreferenced_vertices()
    print(f"[o3d] 去碎片后 {len(mesh.vertices)} 顶点 / {len(mesh.triangles)} 面 (连通块 {len(cluster_n_tri)})")

    mesh = mesh.simplify_quadric_decimation(args.target_tris)
    mesh.remove_unreferenced_vertices()
    mesh.remove_degenerate_triangles()
    mesh.compute_vertex_normals()
    print(f"[o3d] 简化后 {len(mesh.vertices)} 顶点 / {len(mesh.triangles)} 面  t={time.time()-t0:.1f}s")

    out = Path(args.out_dir) if args.out_dir else Path(args.inputs[0]).resolve().parent
    out.mkdir(parents=True, exist_ok=True)
    o3d.io.write_triangle_mesh(str(out / "mesh_poisson.ply"), mesh)
    o3d.io.write_triangle_mesh(str(out / "mesh_poisson.obj"), mesh)
    o3d.io.write_triangle_mesh(str(out / "mesh_poisson.stl"), mesh)
    for f in ("mesh_poisson.ply", "mesh_poisson.obj", "mesh_poisson.stl"):
        print(f"[o3d] 写出 {f} {(out/f).stat().st_size/1e6:.2f} MB")

    # 用 trimesh 渲染预览
    import trimesh
    tm = trimesh.Trimesh(vertices=np.asarray(mesh.vertices), faces=np.asarray(mesh.triangles), process=False)
    from mesh_from_cloud import render_mesh
    if not args.no_render:
        render_mesh(tm, out, prefix="mesh_poisson")
    print(f"[o3d] 用时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
