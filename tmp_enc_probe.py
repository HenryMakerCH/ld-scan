#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AS5600 接线上电自检：读 #ENC 行，静止时看抖动，转动 ±90° 看角度与方向
用法: python tmp_enc_probe.py
"""
import re
import socket
import time

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
RE_ENC = re.compile(rb"#ENC (\d+) (\d+) (\d+)")


class Conn:
    def __init__(self):
        self.s = socket.socket()
        self.s.settimeout(0.05)
        self.s.connect((HOST, PORT))
        self.buf = b""
        self.last = None      # (raw, st, ok)
        self.lines = []

    def poll(self, dur):
        end = time.time() + dur
        while time.time() < end:
            try:
                d = self.s.recv(4096)
            except socket.timeout:
                continue
            self.buf += d
            while True:
                i = self.buf.find(b"#ENC ")
                if i < 0:
                    self.buf = self.buf[-64:]
                    break
                j = self.buf.find(b"\n", i)
                if j < 0:
                    break
                line = self.buf[i:j]
                self.buf = self.buf[j:]
                m = RE_ENC.match(line + b" ")
                if m:
                    self.last = (int(m.group(1)), int(m.group(2)), int(m.group(3)))
                    self.lines.append(self.last)
        return self.last

    def send(self, b):
        self.s.sendall(b)

    def wait_done(self, timeout=20):
        end = time.time() + timeout
        buf = b""
        while time.time() < end:
            try:
                buf += self.s.recv(4096)
            except socket.timeout:
                continue
            if b"#STEP done" in buf:
                return True
        return False

    def deg(self):
        raw, st, ok = self.last or (0, 0, 0)
        return raw * 360.0 / 4096.0


c = Conn()
c.send(S.START_CMD)          # 雷达停着时没有数据流 → 固件不会发 #ENC
time.sleep(1.0)
print("等 #ENC 帧 ...")
c.poll(1.5)
print("  last:", c.last, " 共", len(c.lines), "行")
if not c.lines:
    raise SystemExit("没收到 #ENC：#ENC 没发出来或编译没烧进去")
raw, st, ok = c.last
md = (st >> 5) & 1
ml = (st >> 4) & 1
mh = (st >> 3) & 1
print("  raw=%d (%.2f°)  status=0x%02X  ok=%d  MD(有磁铁)=%d ML(太弱)=%d MH(太强)=%d" %
      (raw, raw * 360 / 4096, st, ok, md, ml, mh))

# 静止抖动
vals = []
t_end = time.time() + 2.0
while time.time() < t_end:
    v = c.poll(0.2)
    if v:
        vals.append(v[0])
if vals:
    dev = [(((v - vals[0]) + 2048) % 4096) - 2048 for v in vals]
    print("  静止 2 s: n=%d  抖动峰峰 %d counts (%.3f°)  最小/最大 %d/%d" %
          (len(vals), max(dev) - min(dev), (max(dev) - min(dev)) * 360 / 4096, min(dev), max(dev)))

# 转动检查
c.send(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.3)
c.send(S.stepper_frame(S.OP_ZERO))
time.sleep(0.3)
c.poll(0.3)
e0 = c.last[0]
print("零点 raw=%d" % e0)

for rel_deg in (90, -90):
    steps = int(round(rel_deg * 3200 / 360))
    c.send(S.stepper_frame(S.OP_REL, steps, 300))
    okd = c.wait_done()
    c.poll(0.3)
    e1 = c.last[0]
    d = ((e1 - e0 + 2048) % 4096) - 2048
    print("  转 %+d° (done=%s): raw %d → %d  Δ=%+d counts (%+.2f°)  理论 %.0f°" %
          (rel_deg, okd, e0, e1, d, d * 360 / 4096, rel_deg))
    e0 = e1

c.send(S.stepper_frame(S.OP_EN, 0))
print("完成（电机已关励磁）")
