#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""同时看串口 + 试连 TCP 8889：确认 ESP 的 TCP server 是否在监听"""
import socket
import threading
import time

import serial

lines = []
stop = False


def ser_loop():
    s = serial.Serial("COM8", 115200, timeout=0.2)
    t_end = time.time() + 12
    buf = b""
    while time.time() < t_end:
        d = s.read(2048)
        if d:
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                t = line.decode("utf-8", "replace").strip()
                if t:
                    lines.append((round(time.time() % 1000, 2), t))
    s.close()


th = threading.Thread(target=ser_loop, daemon=True)
th.start()
time.sleep(2)
for k in range(4):
    t0 = time.time()
    try:
        s = socket.create_connection(("192.168.1.101", 8889), timeout=5)
        print("TCP OK after %.2fs" % (time.time() - t0))
        s.close()
        break
    except Exception as e:
        print("try %d fail %s %.1fs" % (k, type(e).__name__, time.time() - t0))
    time.sleep(1)
th.join()
for ts, l in lines[-14:]:
    print("  ser:", l)
