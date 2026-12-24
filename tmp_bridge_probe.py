#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""探针：驻留在若干 yaw 角度，测 TCP 数据流是否卡顿（怀疑丢点和云台角度有关）
  - 每站停 4 s：统计 bytes/s、帧/s、最大 chunk 间隔、>0.1s 的停顿次数
  - 结束回 0、关电机、停雷达
用法: python tmp_bridge_probe.py [yaw ...]   默认 -64 32 0 -90 90 -20
"""
import socket
import sys
import time

import scan_low as S

targets = [float(x) for x in sys.argv[1:]] or [-64, 32, 0, -90, 90, -20]

s = socket.socket()
s.settimeout(3)
s.connect(("192.168.1.101", 8889))
s.settimeout(0.05)
s.sendall(S.START_CMD)
time.sleep(0.5)
s.sendall(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.2)
s.sendall(S.stepper_frame(S.OP_ZERO))       # 当前位置 = 0
time.sleep(0.2)


def drain(t):
    """清空接收"""
    end = time.time() + t
    while time.time() < end:
        try:
            s.recv(4096)
        except socket.timeout:
            pass


def move(yaw):
    steps = int(round(yaw * S.STEPS_PER_REV / 360.0))
    s.sendall(S.stepper_frame(S.OP_ABS, steps, 100))
    # 等 "#STEP done"
    buf = b""
    end = time.time() + 20
    while time.time() < end:
        try:
            buf += s.recv(4096)
        except socket.timeout:
            continue
        if b"#STEP done" in buf:
            return True
    return False


print("%8s %10s %8s %10s %10s" % ("yaw", "bytes/s", "帧/s", "最大间隔ms", "停顿>0.1s"))
for y in targets:
    move(y)
    drain(0.4)
    t_end = time.time() + 4.0
    total = 0
    frames = 0
    t_last = time.time()
    max_gap = 0.0
    stalls = 0
    carry = 0
    while time.time() < t_end:
        try:
            d = s.recv(8192)
        except socket.timeout:
            now = time.time()
            g = now - t_last
            if g > max_gap:
                max_gap = g
            if g > 0.10:
                stalls += 1
                t_last = now
            continue
        now = time.time()
        g = now - t_last
        if g > max_gap:
            max_gap = g
        if g > 0.10:
            stalls += 1
        t_last = now
        total += len(d)
        carry += len(d)
        frames += carry // 47
        carry %= 47
    print("%8.1f %10.0f %8.0f %10.1f %10d" % (y, total / 4.0, frames / 4.0, 1000 * max_gap, stalls), flush=True)

move(0.0)
s.sendall(S.stepper_frame(S.OP_EN, 0))
time.sleep(0.2)
s.sendall(S.STOP_CMD)
print("已回 0°、关电机、停雷达")
