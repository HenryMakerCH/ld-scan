#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""重复性测试：0 ↔ +90 来回几趟，看同一指令位的编码器读数是否一致（是否丢步）"""
import re
import socket
import time

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
RE_ENC = re.compile(rb"#ENC (\d+) (\d+) (\d+)")

s = socket.socket()
s.settimeout(0.05)
s.connect((HOST, PORT))
buf = b""
last = None


def poll(dur):
    global buf, last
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


def wait_done(timeout=25):
    end = time.time() + timeout
    b = b""
    while time.time() < end:
        try:
            b += s.recv(4096)
        except socket.timeout:
            continue
        if b"#STEP done" in b:
            return True
    return False


s.sendall(S.START_CMD)
time.sleep(0.8)
poll(0.5)
s.sendall(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.2)
e0 = last[0]
print("起始 raw=%d" % e0)
for i in range(3):
    for tgt, steps in (("0", 0), ("+90", 800)):
        s.sendall(S.stepper_frame(S.OP_ABS, steps, 500))
        ok = wait_done()
        poll(0.4)
        d = ((last[0] - e0 + 2048) % 4096) - 2048
        print("第%d轮 → %-3s done=%s raw=%4d  相对起点 %+7.2f°" % (i + 1, tgt, ok, last[0], d * 360 / 4096))
s.sendall(S.stepper_frame(S.OP_EN, 0))
