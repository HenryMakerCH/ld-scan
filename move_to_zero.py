#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把平台移回坐标 0（固件里的绝对步数 0）：python move_to_zero.py"""
import socket
import time

HOST, PORT = "192.168.1.101", 8889


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def frame(op: int, value: int = 0, speed: int = 0) -> bytes:
    b = bytearray([0xF0, op]) + int(value).to_bytes(4, "little", signed=True)
    b.append(0 if speed <= 0 else max(1, min(255, round(speed / 25))))
    b.append(crc8(bytes(b)))
    return bytes(b)


def main():
    s = socket.create_connection((HOST, PORT), timeout=4)
    s.settimeout(0.3)
    buf = b""
    t0 = time.time()
    s.sendall(frame(0x12, 1))          # 使能
    s.sendall(frame(0x11, 0, 600))      # 绝对 0，速度 600 步/s
    done = False
    while time.time() - t0 < 25 and not done:
        try:
            d = s.recv(8192)
        except socket.timeout:
            continue
        buf += d
        while b"#STEP" in buf:
            i = buf.find(b"#STEP"); j = buf.find(b"\n", i)
            if j < 0: break
            line = buf[i:j].decode("ascii", "replace"); buf = buf[j + 1:]
            print(line)
            if "done" in line: done = True
    s.sendall(frame(0x12, 0))          # 失能
    s.close()
    print("moved to zero" if done else "TIMEOUT")


if __name__ == "__main__":
    main()
