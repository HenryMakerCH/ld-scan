#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只测链路：START 雷达 → 不转电机，连着 TCP 读 N 秒，统计每秒字节率（看有没有塌陷）+ 串口 rssi"""
import re
import socket
import sys
import threading
import time
import sys as _sys, os as _os
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

import scan_low as S

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
HOST, PORT = "192.168.1.101", 8889

# --- 串口线程：抓 rssi / txp ---
rssi_vals = []
stop = False


def ser_loop():
    try:
        import serial
        sp = serial.Serial("COM8", 115200, timeout=0.2)
    except Exception:
        return
    buf = b""
    t_end = time.time() + DUR + 5
    while time.time() < t_end and not stop:
        d = sp.read(2048)
        if not d:
            continue
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            m = re.search(rb"rssi=(-?\d+)", line)
            if m:
                rssi_vals.append(int(m.group(1)))


th = threading.Thread(target=ser_loop, daemon=True)
th.start()

s = None
for k in range(6):
    try:
        s = socket.create_connection((HOST, PORT), timeout=5)
        break
    except Exception as e:
        print("connect fail", type(e).__name__)
        time.sleep(2)
if s is None:
    raise SystemExit("连不上")
s.settimeout(0.2)
s.sendall(S.START_CMD)
time.sleep(1.5)

per_sec = []
t_start = time.time()
cur_t = 0
cur_n = 0
total = 0
last_print = time.time()
while time.time() - t_start < DUR:
    try:
        d = s.recv(65536)
    except socket.timeout:
        continue
    if not d:
        print("连接断开!")
        break
    total += len(d)
    cur_n += len(d)
    now = time.time()
    if int(now - t_start) > cur_t:
        per_sec.append(cur_n)
        cur_t = int(now - t_start)
        cur_n = 0
s.sendall(S.STOP_CMD)
s.close()
stop = True
if per_sec:
    arr = per_sec[1:] if len(per_sec) > 2 else per_sec
    print("每秒字节数: min %d  median %d  max %d  (期望 ~20000 B/s)" % (min(arr), sorted(arr)[len(arr) // 2], max(arr)))
    low = [i + 1 for i, v in enumerate(arr) if v < 0.7 * (sorted(arr)[len(arr) // 2] or 1)]
    print("低速率秒(<70%%中位): %s" % (low if len(low) < 40 else "%d 秒, 前 20: %s" % (len(low), low[:20])))
if rssi_vals:
    print("rssi: min %d max %d (n=%d)" % (min(rssi_vals), max(rssi_vals), len(rssi_vals)))
print("总字节 %d / %d s = %.1f kB/s" % (total, DUR, total / DUR / 1000))
