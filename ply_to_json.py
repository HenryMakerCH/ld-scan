#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 scans/xxx.ply 转成网页能直接 fetch 的 JSON（扁平 [x,y,z,d,...]），用于回放已扫点云"""
import json
import sys
from pathlib import Path

src = Path(sys.argv[1])
dst = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("D:/hermes/ld-lidar/web/cloud_last.json")

out = []
n = 0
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
        if d < 20 or d > 3500:
            continue
        out.append(round(x, 1)); out.append(round(y, 1)); out.append(round(z, 1)); out.append(round(d, 1))
        n += 1
dst.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
print(f"{src.name}: {n} pts -> {dst} ({dst.stat().st_size/1e6:.1f} MB)")
