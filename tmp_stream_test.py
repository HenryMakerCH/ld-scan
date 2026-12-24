#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""缓冲区固件体检：连上 → START → 统计 3 s 的字节率 / #ENC 行数 / 有效帧率"""
import socket
import time

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
s = socket.socket()
s.settimeout(1.0)
s.connect((HOST, PORT))
s.settimeout(0.05)
s.sendall(S.START_CMD)
time.sleep(1.0)
# drain
while True:
    try:
        s.recv(65536)
    except socket.timeout:
        break

t0 = time.time()
total = 0
enc = 0
buf = b""
while time.time() - t0 < 3.0:
    try:
        d = s.recv(65536)
    except socket.timeout:
        continue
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
dt = time.time() - t0
print("3 s: 收到 %d 字节 → %.1f kB/s  #ENC %d 行" % (total, total / dt / 1000, enc))
s.sendall(S.STOP_CMD)
s.close()
