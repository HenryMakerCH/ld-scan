#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把云台转到指定角度（相对当前固件零点），打印编码器读数。用法: python tmp_goto.py 90"""
import re
import socket
import sys
import time

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
RE_ENC = re.compile(rb"#ENC (\d+) (\d+) (\d+)")
tgt = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0

s = socket.socket()
s.settimeout(0.05)
s.connect((HOST, PORT))


def read_enc(dur=0.6):
    buf = b""
    last = None
    end = time.time() + dur
    while time.time() < end:
        try:
            buf += s.recv(4096)
        except socket.timeout:
            pass
        while True:
            i = buf.find(b"#ENC ")
            if i < 0:
                break
            j = buf.find(b"\n", i)
            if j < 0:
                break
            m = RE_ENC.match(buf[i:j] + b" ")
            buf = buf[j:]
            if m:
                last = (int(m.group(1)), int(m.group(2)), int(m.group(3)))
    return last


def wait_done(timeout=30):
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        try:
            buf += s.recv(4096)
        except socket.timeout:
            continue
        if b"#STEP done" in buf:
            return True
    return False


s.sendall(S.START_CMD)
time.sleep(0.8)
e_before = read_enc(0.6)
s.sendall(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.2)
steps = int(round(tgt * 3200 / 360))
s.sendall(S.stepper_frame(S.OP_ABS, steps, 500))
ok = wait_done()
e_after = read_enc(0.8)
print("起点 enc raw=%s (%.2f°) status=0x%02X" % (e_before[0], e_before[0] * 360 / 4096, e_before[1]) if e_before else "起点无读数")
if e_after:
    print("到位 done=%s 目标 %+.1f° → enc raw=%d (%.2f°) status=0x%02X ok=%d" %
          (ok, tgt, e_after[0], e_after[0] * 360 / 4096, e_after[1], e_after[2]))
    if e_before:
        d = ((e_after[0] - e_before[0] + 2048) % 4096) - 2048
        print("本次移动量: %+d counts (%+.2f°)" % (d, d * 360 / 4096))
s.sendall(S.stepper_frame(S.OP_EN, 0))
print("电机已关励磁（保持原地）")
