#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
扫描实时预览（独立进程）：读 run 目录里的 viz_stream.bin（scan_low.py 的 VizFeed 边扫边追加），
分箱 + 3D 散点 → 存 live_XXX.png；默认在 Tk 窗口里实时刷新。

用法: python live_view.py scans/run_20261223_221018 [--every 2] [--headless]
      scan_low.py 会自动 spawn 本脚本；--no-live 时用 --headless（只存 PNG 不弹窗）。
      目录出现 meta.json（扫描结束）后自动退出。
"""
import argparse
import time
from pathlib import Path

import numpy as np

from scan_low import VIZ_DTYPE, bin_grid, to_xyz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--every", type=float, default=2.0, help="刷新间隔 s")
    ap.add_argument("--headless", action="store_true", help="不弹窗，只存 live_*.png")
    a = ap.parse_args()
    run = Path(a.run)

    import matplotlib
    if a.headless:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if not a.headless:
        plt.ion()
    fig = plt.figure(figsize=(10, 7.5), dpi=110)
    ax = fig.add_subplot(111, projection="3d")
    cmap = plt.get_cmap("turbo")
    stream = run / "viz_stream.bin"
    n_png = 0
    last_size = -1

    while True:
        alive = not (run / "meta.json").exists()
        size = stream.stat().st_size if stream.exists() else 0
        if size > VIZ_DTYPE.itemsize * 10 and (size != last_size or alive):
            try:
                rec = np.fromfile(stream, dtype=VIZ_DTYPE)
                n = len(rec)
                stride = 2 if n > 400000 else 1     # 太多就抽稀（预览够用）
                yaw = rec["yaw"][::stride].astype(np.float64)
                a100 = rec["a100"][::stride].astype(np.int64)
                d = rec["d"][::stride].astype(np.float64)
                elev_c, yaw_c, dmed, cnt = bin_grid(yaw, a100, d, 0.5, 0.5)
                if len(dmed):
                    X, Y, Z = to_xyz(yaw_c, elev_c, dmed, 180.0, 90.0, True)
                    st = max(1, len(X) // 40000)
                    ax.clear()
                    ax.scatter(X[::st], Y[::st], Z[::st], s=1.2,
                               c=np.clip(dmed[::st] / 3500.0, 0, 1), cmap=cmap, vmin=0, vmax=1, linewidths=0)
                    lim = 2600
                    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-200, lim)
                    ax.set_box_aspect((1, 1, 0.55))
                    ax.view_init(elev=25, azim=-120)
                    ax.set_title("samples=%d  bins=%d  %s" %
                                 (n, len(dmed), "" if alive else "DONE"), fontsize=9)
                    n_png += 1
                    fig.savefig(run / f"live_{n_png:03d}.png", bbox_inches="tight")
                    if not a.headless:
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()
                last_size = size
            except Exception as e:
                print("[viz] fail", e, flush=True)
        if not alive:
            break
        if a.headless:
            time.sleep(a.every)
        else:
            try:
                plt.pause(a.every)
            except Exception:
                break
    plt.close(fig)


if __name__ == "__main__":
    main()

