#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""读 ESP32 USB CDC 串口 5 秒看启动/连接日志"""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM8"
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
s = serial.Serial(port, 115200, timeout=0.2)
end = time.time() + dur
print("--- %s ---" % port)
while time.time() < end:
    d = s.read(4096)
    if d:
        sys.stdout.write(d.decode("utf-8", "replace"))
        sys.stdout.flush()
s.close()
print("\n--- end ---")
