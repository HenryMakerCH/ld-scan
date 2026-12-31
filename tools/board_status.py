#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""新板子模块体检 v2（按字节流解析，不按行切）"""
import re
import socket
import time
import sys as _sys, os as _os
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

import scan_low as S

HOST, PORT = "192.168.1.101", 8889


def conn():
    for k in range(8):
        try:
            return socket.create_connection((HOST, PORT), timeout=5)
        except Exception:
            time.sleep(2)
    raise SystemExit("连不上")


def grab(s, dur):
    out = bytearray()
    t_end = time.time() + dur
    s.settimeout(0.2)
    while time.time() < t_end:
        try:
            d = s.recv(65536)
        except socket.timeout:
            continue
        if not d:
            break
        out.extend(d)
    return bytes(out)


s = conn()
s.sendall(S.START_CMD)
time.sleep(1.0)
raw = grab(s, 3.0)

enc_re = re.compile(rb"#ENC (\d+) (\d+) (\d+)\n")
enc = [(int(a), int(b), int(c)) for a, b, c in enc_re.findall(raw)]
clean = enc_re.sub(b"", raw)

frames = 0
i = 0
pts = 0
while i + S.FRAME_LEN <= len(clean):
    if clean[i] == 0x54 and clean[i + 1] == 0x2C and S.crc8(clean[i:i + S.FRAME_LEN - 1]) == clean[i + S.FRAME_LEN - 1]:
        frames += 1
        pts += 12
        i += S.FRAME_LEN
    else:
        i += 1
print("[雷达] 3 s: 合法帧 %d (%.0f 帧/s, %.0f 点/s)  raw %d B = %.1f kB/s"
      % (frames, frames / 3, pts / 3, len(raw), len(raw) / 3 / 1000))
print("  解析率 %.1f%%  #ENC 行 %d (%.0f 行/s)" % (100.0 * frames * S.FRAME_LEN / max(1, len(clean)), len(enc), len(enc) / 3))

if enc:
    raws = [e[0] for e in enc if e[2] == 1]
    st = enc[-1][1]
    print("[AS5600] 行 %d status=0x%02X ok=%d MD=%d ML=%d MH=%d" %
          (len(enc), st, enc[-1][2], (st >> 5) & 1, (st >> 4) & 1, (st >> 3) & 1))
    if raws:
        print("   raw min %d max %d 抖 %d (%.3f°) 末值 %d → %.2f°" %
              (min(raws), max(raws), max(raws) - min(raws), (max(raws) - min(raws)) * 360 / 4096,
               raws[-1], raws[-1] * 360 / 4096))
        z = S.ENC_ZERO.get("raw_zero") if isinstance(S.ENC_ZERO, dict) else S.ENC_ZERO
        print("   enc_zero raw_zero =", z)
    else:
        print("   !!! I2C 读不到 AS5600 (ok=0)")

grab(s, 0.3)
s.sendall(S.stepper_frame(S.OP_STATUS))
time.sleep(0.4)
r2 = grab(s, 0.6)
hits = re.findall(rb"#STEP[^\n]*", r2)
print("[TMC2209] OP_STATUS:", [h.decode("ascii", "replace") for h in hits] or "无回复")

s.sendall(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.3)
r3 = grab(s, 0.5)
print("  OP_EN 1:", [h.decode("ascii", "replace") for h in re.findall(rb"#STEP[^\n]*", r3)] or "无回复")

s.sendall(S.stepper_frame(S.OP_EN, 0))
time.sleep(0.2)
grab(s, 0.3)
s.sendall(S.STOP_CMD)
s.close()
