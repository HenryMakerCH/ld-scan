#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
精细点云后处理：把一个或多个 scan_low.py 产出的 raw.npz 合并 → 分箱中位数 → PLY。
可以反复调参重跑，不用重新扫描（原始样本都在 raw.npz 里）。

用法:
  python refine.py scans/run_sweep_8p                       # 用 run 目录
  python refine.py scans/run_sweep_8p/raw.npz --ybin 1.0    # 调粗方位角分箱
  python refine.py scans/run_a/raw.npz scans/run_b/raw.npz  # 多批合并
  python refine.py scans/run_sweep_8p --gallery scans/run_sweep_8p/shots --min-count 2
"""
import argparse
import json
from pathlib import Path

import numpy as np

from scan_low import bin_grid, to_xyz

HERE = Path(__file__).resolve().parent


def load_npz(paths):
    yaw, a100, d, c, p, meta = [], [], [], [], [], []
    off = 0
    for pth in paths:
        pth = Path(pth)
        if pth.is_dir():
            pth = pth / "raw.npz"
        z = np.load(pth)
        y = z["yaw"].astype(np.float64)
        yaw.append(y); a100.append(z["a100"].astype(np.int64))
        d.append(z["d"].astype(np.float64)); c.append(z["c"])
        p.append(z["p"].astype(np.int64) + off)
        off += int(z["p"].max()) + 1 if len(z["p"]) else 0
        mp = pth.with_name("meta.json")
        if mp.exists():
            meta.append(json.loads(mp.read_text(encoding="utf-8")))
    return (np.concatenate(yaw), np.concatenate(a100), np.concatenate(d),
            np.concatenate(c), np.concatenate(p), meta)


def write_ply_xyz(path: Path, X, Y, Z, D, max_range=3500.0):
    """二进制 PLY: x y z float + rgb (按距离 turbo 色带)"""
    import matplotlib
    cmap = matplotlib.colormaps["turbo"]
    rgba = (cmap(np.clip(np.asarray(D) / max_range, 0, 1)) * 255).astype(np.uint8)
    n = len(X)
    with open(path, "wb") as f:
        f.write(b"ply\nformat binary_little_endian 1.0\n")
        f.write(b"comment LD/STL lidar low-level sweep, units=mm, z=up, color=distance\n")
        f.write(f"element vertex {n}\n".encode())
        f.write(b"property float x\nproperty float y\nproperty float z\n")
        f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write(b"end_header\n")
        rec = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                 ("r", "u1"), ("g", "u1"), ("b", "u1")])
        rec["x"], rec["y"], rec["z"] = X, Y, Z
        rec["r"], rec["g"], rec["b"] = rgba[:, 0], rgba[:, 1], rgba[:, 2]
        f.write(rec.tobytes())
    return n


def voxel_average(X, Y, Z, D, vs):
    """3D 体素平均（体素内取均值 → 位置连续、无规则网格感）"""
    ix = np.floor(X / vs).astype(np.int64)
    iy = np.floor(Y / vs).astype(np.int64)
    iz = np.floor(Z / vs).astype(np.int64)
    ix -= ix.min(); iy -= iy.min(); iz -= iz.min()
    ny = iy.max() + 1
    nz = iz.max() + 1
    key = (ix * ny + iy) * nz + iz
    o = np.argsort(key, kind="stable")
    ks = key[o]
    starts = np.r_[0, np.flatnonzero(ks[1:] != ks[:-1]) + 1]
    cnt = np.diff(np.r_[starts, len(ks)])
    Xs, Ys, Zs, Ds = X[o], Y[o], Z[o], D[o]
    sx = np.add.reduceat(Xs, starts) / cnt
    sy = np.add.reduceat(Ys, starts) / cnt
    sz = np.add.reduceat(Zs, starts) / cnt
    sd = np.add.reduceat(Ds, starts) / cnt
    return sx, sy, sz, sd, cnt


def render_gallery_xyz(X, Y, Z, D, out_dir: Path, prefix="fine", max_pts=150000):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out_dir.mkdir(parents=True, exist_ok=True)
    stride = max(1, len(X) // max_pts)
    X, Y, Z, dm = X[::stride], Y[::stride], Z[::stride], D[::stride]
    views = [("front", 22, -120), ("left", 15, -30), ("right", 15, 60),
             ("back", 22, 150), ("top", 80, -90), ("low", 4, -100)]
    lim = float(np.percentile(np.hypot(X, Y), 99)) * 1.05
    zlo = min(-200.0, float(Z.min()))
    zmax = float(np.percentile(Z, 99.5)) * 1.1
    for name, el, az in views:
        fig = plt.figure(figsize=(10, 7.5), dpi=110)
        ax = fig.add_subplot(111, projection="3d")
        ax.scatter(X, Y, Z, s=1.2, c=np.clip(dm / 3500.0, 0, 1), cmap="turbo", linewidths=0)
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(zlo, zmax)
        ax.set_box_aspect((1, 1, max(0.35, (zmax - zlo) / (2 * lim))))
        ax.view_init(elev=el, azim=az)
        ax.set_title(f"{prefix}: {len(D)} pts   elev={el} azim={az}", fontsize=9)
        ax.set_xlabel("X mm"); ax.set_ylabel("Y mm"); ax.set_zlabel("Z mm")
        fp = out_dir / f"{prefix}_{name}.png"
        fig.savefig(fp, bbox_inches="tight")
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+", help="run 目录或 raw.npz")
    ap.add_argument("--mode", choices=["binned", "raw", "voxel"], default="voxel",
                    help="binned=角度网格中位数(有量化感) / raw=原始样本 / voxel=3D体素平均(默认,自然)")
    ap.add_argument("--voxel", type=float, default=8.0, help="voxel 模式体素边长 mm")
    ap.add_argument("--ybin", type=float, default=0.5)
    ap.add_argument("--ebin", type=float, default=0.5)
    ap.add_argument("--min-count", type=int, default=1)
    ap.add_argument("--max-range", type=float, default=3500.0)
    ap.add_argument("--roll", type=float, default=180.0)
    ap.add_argument("--mount-h", type=float, default=90.0)
    ap.add_argument("--ccw", action="store_true")
    ap.add_argument("--out", default="", help="PLY 输出路径（默认 <第一个run>/fine_<mode>.ply）")
    ap.add_argument("--gallery", default="", help="渲染多角度 PNG 的目录")
    ap.add_argument("--gallery-from", choices=["out", "raw"], default="out")
    args = ap.parse_args()

    yaw, a100, d, c, p, meta = load_npz(args.inputs)
    print(f"[refine] 样本 {len(d)}，{len(meta) or 1} 批，{int(p.max())+1 if len(p) else 0} 趟")
    rng = (d > 20) & (d < args.max_range)
    yaw, a100, d, p = yaw[rng], a100[rng], d[rng], p[rng]
    print(f"[refine] 量程过滤后 {len(d)}")
    elev = a100 / 100.0
    X0, Y0, Z0 = to_xyz(yaw, elev, d, args.roll, args.mount_h, not args.ccw)

    if args.mode == "binned":
        elev_c, yaw_c, dmed, cnt = bin_grid(yaw, a100, d, args.ybin, args.ebin, args.min_count)
        X, Y, Z = to_xyz(yaw_c, elev_c, dmed, args.roll, args.mount_h, not args.ccw)
        D = dmed
        print(f"[refine] 网格 {args.ybin}°×{args.ebin}° → {len(dmed)} bins ；"
              f"每格样本 中位 {np.median(cnt):.0f} / p10 {np.percentile(cnt, 10):.0f} / 最大 {cnt.max()}")
        # 半批一致性（前后两半各自出中位数，比差值）
        if len(p) and p.max() >= 1:
            mid = (p.max() + 1) // 2
            e1, y1, d1, _ = bin_grid(yaw[p < mid], a100[p < mid], d[p < mid], args.ybin, args.ebin)
            e2, y2, d2, _ = bin_grid(yaw[p >= mid], a100[p >= mid], d[p >= mid], args.ybin, args.ebin)
            k1 = (np.floor(y1 / args.ybin).astype(np.int64) * 100000 + np.floor(e1 / args.ebin).astype(np.int64))
            k2 = (np.floor(y2 / args.ybin).astype(np.int64) * 100000 + np.floor(e2 / args.ebin).astype(np.int64))
            m, i1, i2 = np.intersect1d(k1, k2, return_indices=True)
            if len(m):
                diff = np.abs(d1[i1] - d2[i2])
                print(f"[refine] 半批一致性: 共同 {len(m)} 格 | 中位 {np.median(diff):.1f} mm | p90 {np.percentile(diff, 90):.1f} mm | p99 {np.percentile(diff, 99):.1f} mm")
    elif args.mode == "raw":
        X, Y, Z, D = X0, Y0, Z0, d
        print(f"[refine] raw 样本 → {len(X)} 点")
    else:
        X, Y, Z, D, cnt = voxel_average(X0, Y0, Z0, d, args.voxel)
        print(f"[refine] voxel {args.voxel} mm → {len(X)} 点（体素内样本 中位 {np.median(cnt):.0f} / 最大 {cnt.max()}）")

    default_name = f"fine_{args.mode}.ply"
    out = Path(args.out) if args.out else Path(args.inputs[0]).resolve() / default_name
    if out.suffix.lower() != ".ply":
        out = out / "fine.ply"
    n = write_ply_xyz(out, X, Y, Z, D, args.max_range)
    print(f"[refine] PLY: {out}  {n} pts  {out.stat().st_size/1e6:.2f} MB")

    if args.gallery:
        gd = Path(args.gallery)
        if args.gallery_from == "raw":
            render_gallery_xyz(X0, Y0, Z0, d, gd, prefix=f"{args.mode}_rawview")
        else:
            render_gallery_xyz(X, Y, Z, D, gd, prefix=f"fine_{args.mode}")
        print(f"[refine] gallery: {gd}")


if __name__ == "__main__":
    main()
