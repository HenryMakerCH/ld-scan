#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
步进 90° 测试（测丢步）：
  OP_ZERO 把当前位置定为 0°，OP_ABS 转到 --deg（90° = 800 步，1/16 细分 3200 步/圈），
  打印固件回执 "#STEP done pos=… target=… ms=…"，可选 --back 回 0°。

用法:
  python rot90.py --zero --deg 90 --speed 20
  python rot90.py --deg 90 --speed 50 --back
  python rot90.py --deg 45 --speed 20 --back --loop 4
  python rot90.py --status
"""
import argparse
import socket
import time

import sys as _sys, os as _os
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
from scan_low import stepper_frame, OP_ABS, OP_EN, OP_STATUS, OP_ZERO

HOST, PORT = "192.168.1.101", 8889


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deg", type=float, default=90.0)
    ap.add_argument("--speed", type=int, default=20, help="步/s（固件量化到 5 步/s）")
    ap.add_argument("--zero", action="store_true", help="先把当前位置定为 0°")
    ap.add_argument("--back", action="store_true", help="转完再回 0°")
    ap.add_argument("--loop", type=int, default=1, help="重复次数（--back 时来回 loop 次）")
    ap.add_argument("--status", action="store_true", help="只查状态")
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args()

    s = socket.create_connection((args.host, args.port), timeout=5)
    s.settimeout(0.3)
    buf = bytearray()

    def drain(sec=0.4):
        nonlocal buf
        t = time.time()
        while time.time() - t < sec:
            try:
                buf += s.recv(8192)
            except socket.timeout:
                pass
        if b"\n" in buf:
            del buf[:buf.rfind(b"\n") + 1]

    def wait_step(want, timeout):
        """读到含 want 的 #STEP 行为止（其余回执也打印）"""
        nonlocal buf
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                chunk = s.recv(4096)
            except socket.timeout:
                continue
            buf += chunk
            while b"\n" in buf:
                i = buf.find(b"\n")
                line = bytes(buf[:i]); del buf[:i + 1]
                if b"#STEP" not in line:
                    continue
                txt = line.decode("ascii", "replace").strip()
                print("   <- " + txt, flush=True)
                if want in txt:
                    return txt
        print("   ！超时（等含 %r 的回执）" % want, flush=True)
        return None

    drain(0.3)
    s.sendall(stepper_frame(OP_EN, 1)); wait_step("en=", 3.0)

    if args.status:
        s.sendall(stepper_frame(OP_STATUS)); wait_step("status", 3.0)
        s.close(); return

    if args.zero:
        s.sendall(stepper_frame(OP_ZERO)); wait_step("zero", 3.0)
        print("[rot90] 当前位置 = 0°")

    steps = int(round(args.deg * 3200 / 360.0))
    spd_eff = max(1, round(args.speed / 5)) * 5
    print("[rot90] 目标 %.1f° = %d 步，速度 %d 步/s（固件实际 %d）" % (args.deg, steps, args.speed, spd_eff))
    est = abs(steps) / spd_eff + 5.0

    for k in range(args.loop):
        s.sendall(stepper_frame(OP_ABS, steps, args.speed))
        r = wait_step("done", est * 2 + 10)
        if r:
            parts = dict(kv.split("=") for kv in r.split() if "=" in kv)
            pos = parts.get("pos", "?"); ms = int(parts.get("ms", "0") or 0)
            print("[rot90] 第 %d 次：pos=%s（目标 %d）ms=%d → %.2f s，平均 %.1f 步/s" %
                  (k + 1, pos, steps, ms, ms / 1000.0, (abs(steps) * 1000.0 / ms) if ms else 0))
        if args.back:
            s.sendall(stepper_frame(OP_ABS, 0, args.speed))
            wait_step("done", est * 2 + 10)
    s.close()
    print("[rot90] 完成")


if __name__ == "__main__":
    main()
