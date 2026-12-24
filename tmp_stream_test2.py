#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""连不上就重试的流体检：尝试 5 次 connect（每次 5 s 超时），成功就统计 3 s 字节率/#ENC"""
import socket
import time

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
s = None
for k in range(5):
    try:
        s = socket.socket()
        s.settimeout(5.0)
        t0 = time.time()
        s.connect((HOST, PORT))
        print("connect 成功（第 %d 次，%.2f s）" % (k + 1, time.time() - t0))
        break
    except Exception as e:
        print("第 %d 次失败: %r" % (k + 1, e))
        s.close()
        s = None
        time.sleep(1)
if s is None:
    raise SystemExit("连不上")
s.settimeout(0.05)
s.sendall(S.START_CMD)
time.sleep(1.0)
t_drain = time.time() + 1.0
while time.time() < t_drain:
    try:
        s.recv(65536)
    except socket.timeout:
        pass
t0 = time.time()
total = enc = 0
buf = b""
while time.time() - t0 < 3.0:
    try:
        d = s.recv(65536)
    except socket.timeout:
        continue
    if not d:
        break
    total += len(d)
    buf += d
    while True:
        i = buf.find(b"#ENC ")
        if i < 0:
            buf = buf[-16:]
            break
        j = buf.find(b"\n", i)
        if j < 0:
            break
        enc += 1
        buf = buf[j + 1:]
dt = max(1e-6, time.time() - t0)
print("3 s: %d 字节 → %.1f kB/s, #ENC %d 行" % (total, total / dt / 1000, enc))
s.sendall(S.STOP_CMD)
s.close()
