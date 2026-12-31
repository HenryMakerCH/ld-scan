#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把扫描 PLY（ascii, x y z dist ...）转成带颜色的二进制 PLY（x y z + r g b，按距离配色），方便在线 viewer 打开"""
import colorsys
import struct
import sys
from pathlib import Path

src = Path(sys.argv[1])
dst = Path(sys.argv[2]) if len(sys.argv) > 2 else src.with_name(src.stem + "_rgb.ply")
max_range = 3500.0

pts = []
with open(src, "r", encoding="ascii", errors="ignore") as f:
    header = True
    for line in f:
        if header:
            if line.strip() == "end_header":
                header = False
            continue
        p = line.split()
        if len(p) < 4:
            continue
        x, y, z, d = float(p[0]), float(p[1]), float(p[2]), float(p[3])
        pts.append((x, y, z, d))

n = len(pts)
with open(dst, "wb") as f:
    f.write(b"ply\nformat binary_little_endian 1.0\n")
    f.write(b"comment LD/STL lidar 360x180 spherical scan, units=mm, z=up, color=distance\n")
    f.write(f"element vertex {n}\n".encode())
    f.write(b"property float x\nproperty float y\nproperty float z\n")
    f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write(b"end_header\n")
    for x, y, z, d in pts:
        t = min(1.0, max(0.0, d / max_range))
        r, g, b = colorsys.hls_to_rgb(200.0 * t / 360.0, 0.58 + 0.08 * (1 - t), 1.0)   # 与网页同款色带
        f.write(struct.pack("<fffBBB", x, y, z, int(r * 255), int(g * 255), int(b * 255)))
print(f"{dst} : {n} pts, {dst.stat().st_size/1e6:.2f} MB")
