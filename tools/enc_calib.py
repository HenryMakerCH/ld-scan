#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""5° 步进线性度表（±90°）：指令角 vs 编码器角，存成 json 供校准"""
import json
import re
import socket
import time
import sys as _sys, os as _os
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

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
print("零点 raw=%d status=0x%02X" % (e0, c.last[1]))

rows = []
for tgt in range(-90, 91, 5):
    steps = int(round(tgt * 3200 / 360))
    c.send(S.stepper_frame(S.OP_ABS, steps, 500))
    if not c.wait_done():
        print("  %+d 超时" % tgt)
        continue
    c.poll(0.2)
    raw = c.last[0]
    d = ((raw - e0 + 2048) % 4096) - 2048
    deg = d * 360.0 / 4096.0
    rows.append(dict(cmd=tgt, raw=raw, enc=round(deg, 3), err=round(deg - tgt, 3)))
    print("%+4d° raw=%4d enc=%+8.3f err=%+.3f" % (tgt, raw, deg, deg - tgt))

c.send(S.stepper_frame(S.OP_ABS, 0, 500))
c.wait_done()
c.send(S.stepper_frame(S.OP_EN, 0))

es = [r["err"] for r in rows]
print("峰峰偏差 %.3f°  RMS %.3f°  点数 %d" % (max(es) - min(es), (sum(e * e for e in es) / len(es)) ** 0.5, len(rows)))
with open("enc_calib.json", "w", encoding="utf-8") as f:
    json.dump(dict(enc0=e0, status=c.last[1], rows=rows), f, ensure_ascii=False, indent=1)
print("写出 enc_calib.json")
