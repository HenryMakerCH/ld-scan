#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点云 → voxel 占据栅格 → 高斯平滑 → marching cubes → 三角网格 (mesh)。
输出 .ply / .obj / .stl，并渲染 3 个角度的预览 PNG。

用法:
  python mesh_from_cloud.py scans/run_sweep_8p scans/run_sweep_16p scans/run_multi --voxel 15
"""
import argparse
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes
import trimesh

from refine import load_npz
from scan_low import to_xyz


def build_mesh(X, Y, Z, vs=15.0, sigma=1.0, level=0.15, max_faces=60000):
    lo = np.array([X.min(), Y.min(), Z.min()]) - 3 * vs
    hi = np.array([X.max(), Y.max(), Z.max()]) + 3 * vs
    dims = np.ceil((hi - lo) / vs).astype(int) + 1
    ix = np.floor((X - lo[0]) / vs).astype(np.int64)
    iy = np.floor((Y - lo[1]) / vs).astype(np.int64)
    iz = np.floor((Z - lo[2]) / vs).astype(np.int64)
    vol = np.zeros(tuple(dims), dtype=np.float32)
    vol[ix, iy, iz] = 1.0
    print(f"[mesh] 栅格 {dims[0]}×{dims[1]}×{dims[2]} = {np.prod(dims)/1e6:.1f}M 体素, 占据 {int(vol.sum())} ({100*vol.mean():.2f}%)")
    if sigma > 0:
        vol = gaussian_filter(vol, sigma=sigma)
        print(f"[mesh] 高斯平滑 sigma={sigma} 后 max={vol.max():.3f}")
    verts, faces, normals, _ = marching_cubes(vol, level=level, spacing=(vs, vs, vs))
    verts = verts + lo
    print(f"[mesh] marching cubes: {len(verts)} 顶点, {len(faces)} 三角面")
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    mesh.remove_unreferenced_vertices()
    try:
        mesh.fix_normals()
    except Exception as e:
        print("[mesh] fix_normals skip:", e)
    if len(mesh.faces) > max_faces:
        try:
            from fast_simplification import simplify
            mesh = simplify(mesh, target_count=max_faces)
            print(f"[mesh] 简化到 {len(mesh.vertices)} 顶点 / {len(mesh.faces)} 面")
        except Exception as e:
            print("[mesh] 未装 fast_simplification，跳过简化:", e)
    return mesh


def render_mesh(mesh: trimesh.Trimesh, out_dir: Path, prefix="mesh", views=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    out_dir.mkdir(parents=True, exist_ok=True)
    V = np.asarray(mesh.vertices)
    F = np.asarray(mesh.faces)
    # 面法线光照着色
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = n / np.maximum(ln, 1e-9)
    light = np.array([0.35, 0.45, 0.82]); light /= np.linalg.norm(light)
    shade = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
    base = np.array([0.30, 0.65, 0.95])
    fcol = np.clip(shade[:, None] * base[None, :] * 1.25, 0, 1)

    cx, cy = V[:, 0].mean(), V[:, 1].mean()
    r = np.percentile(np.hypot(V[:, 0] - cx, V[:, 1] - cy), 99) * 1.05
    zlo, zhi = V[:, 2].min(), V[:, 2].max()
    if views is None:
        views = [("front", 20, -120), ("top", 75, -90), ("side", 15, -30)]
    for name, el, az in views:
        fig = plt.figure(figsize=(10, 7.5), dpi=110)
        ax = fig.add_subplot(111, projection="3d")
        pc = Poly3DCollection(tri, facecolors=fcol, edgecolors="none", linewidths=0)
        ax.add_collection3d(pc)
        ax.set_xlim(cx - r, cx + r); ax.set_ylim(cy - r, cy + r); ax.set_zlim(zlo, zhi)
        ax.set_box_aspect((1, 1, max(0.3, (zhi - zlo) / (2 * r))))
        ax.view_init(elev=el, azim=az)
        ax.set_title(f"{prefix}: {len(V)} v / {len(F)} f", fontsize=9)
        fig.savefig(out_dir / f"{prefix}_{name}.png", bbox_inches="tight")
        plt.close(fig)
    print(f"[mesh] 预览图: {out_dir}/{prefix}_*.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--voxel", type=float, default=15.0, help="栅格体素边长 mm")
    ap.add_argument("--sigma", type=float, default=1.0, help="高斯平滑 sigma(体素单位)")
    ap.add_argument("--level", type=float, default=0.15, help="marching cubes 等值面阈值")
    ap.add_argument("--max-faces", type=int, default=60000)
    ap.add_argument("--max-range", type=float, default=3500.0)
    ap.add_argument("--out-dir", default="")
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()

    t0 = time.time()
    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    m = (d > 20) & (d < args.max_range)
    yaw, d = yaw[m], d[m]
    a100 = a100[m]
    X, Y, Z = to_xyz(yaw, a100 / 100.0, d)
    print(f"[mesh] 输入: {len(d)} 采样点, 范围 X[{X.min():.0f},{X.max():.0f}] Y[{Y.min():.0f},{Y.max():.0f}] Z[{Z.min():.0f},{Z.max():.0f}]")

    mesh = build_mesh(X, Y, Z, args.voxel, args.sigma, args.level, args.max_faces)
    out = Path(args.out_dir) if args.out_dir else Path(args.inputs[0]).resolve().parent / "mesh_out"
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("ply", "obj", "stl"):
        fp = out / f"mesh_{int(args.voxel)}mm.{ext}"
        mesh.export(fp)
        print(f"[mesh] 写出 {fp} ({fp.stat().st_size/1e6:.2f} MB)")
    try:
        print(f"[mesh] 体积 {mesh.volume:.0f} mm³, 面积 {mesh.area:.0f} mm², watertight={mesh.is_watertight}")
    except Exception:
        pass
    if not args.no_render:
        render_mesh(mesh, out, prefix=f"mesh_{int(args.voxel)}mm")
    print(f"[mesh] 用时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
