#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校验校准表：在表外角度（半格偏移 -87.5..+87.5）测「指令角 vs 编码器角」修正前后残差"""
import re
import socket
import time

import numpy as np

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
c.send(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.3)
c.send(S.stepper_frame(S.OP_ZERO))
time.sleep(0.3)
c.poll(0.4)
e0 = c.last[0]
print("零点 raw=%d  ENC_CAL=%s" % (e0, "有" if S.ENC_CAL is not None else "无"))

raw_err, cor_err = [], []
for tgt in (-87.5 + 5 * k for k in range(36)):
    steps = int(round(tgt * 3200 / 360))
    c.send(S.stepper_frame(S.OP_ABS, steps, 500))
    if not c.wait_done():
        print("  %+.1f 超时" % tgt)
        continue
    c.poll(0.2)
    d = ((c.last[0] - e0 + 2048) % 4096) - 2048
    deg = d * 360.0 / 4096.0
    fixed = float(S.enc_correction(np.array([deg]), e0, S.ENC_CAL)[0])
    raw_err.append(deg - tgt)
    cor_err.append(fixed - tgt)
    print("%+7.1f  enc=%+8.3f  原误差 %+.3f  修正后 %+.3f" % (tgt, deg, deg - tgt, fixed - tgt))

c.send(S.stepper_frame(S.OP_ABS, 0, 500))
c.wait_done()
c.send(S.stepper_frame(S.OP_EN, 0))
for tag, e in (("修正前", raw_err), ("修正后", cor_err)):
    e = np.array(e)
    print("%s: 峰峰 %.3f°  RMS %.3f°  max|e| %.3f°" % (tag, e.max() - e.min(), (e ** 2).mean() ** 0.5, np.abs(e).max()))
