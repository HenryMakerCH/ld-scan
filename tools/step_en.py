#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 ESP32 步进发使能/失能指令：python step_en.py 0|1"""
import socket
import sys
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
    on = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    s = socket.create_connection((HOST, PORT), timeout=4)
    s.settimeout(0.5)
    s.sendall(frame(0x12, on))
    buf = b""
    end = time.time() + 2.0
    while time.time() < end:
        try:
            d = s.recv(8192)
        except socket.timeout:
            continue
        buf += d
        i = buf.find(b"#STEP")
        if i >= 0 and buf.find(b"\n", i) > i:
            print(buf[i:buf.find(b"\n", i)].decode("ascii", "replace"))
            break
    s.close()


if __name__ == "__main__":
    main()
