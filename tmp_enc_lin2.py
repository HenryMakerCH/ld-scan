#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""编码器线性度（限于工作范围 ±90°）：15° 步进，比对「指令角」与「编码器角」"""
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
        self.last = (0, 0, 0)

    def poll(self, dur):
        end = time.time() + dur
        while time.time() < end:
            try:
                self.buf += self.s.recv(4096)
            except socket.timeout:
                continue
            while True:
                i = self.buf.find(b"#ENC ")
                if i < 0:
                    self.buf = self.buf[-64:]
                    break
                j = self.buf.find(b"\n", i)
                if j < 0:
                    break
                m = RE_ENC.match(self.buf[i:j] + b" ")
                self.buf = self.buf[j:]
                if m:
                    self.last = (int(m.group(1)), int(m.group(2)), int(m.group(3)))
        return self.last

    def send(self, b):
        self.s.sendall(b)

    def wait_done(self, timeout=25):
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


c = Conn()
c.send(S.START_CMD)
time.sleep(1.0)
c.poll(1.2)
print("enc:", c.last, " status=0x%02X" % c.last[1])
c.send(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.3)
c.send(S.stepper_frame(S.OP_ZERO))
time.sleep(0.3)
c.poll(0.4)
e0 = c.last[0]
print("零点 raw=%d" % e0)
print("%8s %8s %10s %10s" % ("指令角", "raw", "编码器角", "偏差°"))
errs = []
for tgt in range(-90, 91, 15):
    steps = int(round(tgt * 3200 / 360))
    c.send(S.stepper_frame(S.OP_ABS, steps, 400))
    if not c.wait_done():
        print("  %+7d 超时" % tgt)
        continue
    c.poll(0.25)
    raw = c.last[0]
    d = ((raw - e0 + 2048) % 4096) - 2048
    deg = d * 360.0 / 4096.0
    errs.append(deg - tgt)
    print("%+8d %8d %+10.2f %+10.2f" % (tgt, raw, deg, deg - tgt))
c.send(S.stepper_frame(S.OP_ABS, 0, 400))
c.wait_done()
c.send(S.stepper_frame(S.OP_EN, 0))
if errs:
    print("偏差 最小 %+.2f 最大 %+.2f 峰峰 %.2f°" % (min(errs), max(errs), max(errs) - min(errs)))
print("完成")
