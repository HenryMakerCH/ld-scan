#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 1/4 圈内来回走的循环（调 VREF 用）：+N 步 → 等 1 s → -N 步 → 等 1 s → 无限循环

用法:
    python stepper_cycle.py                # 默认 800 步(=90° @1/16) 1000 步/s 间隔 1s
    python stepper_cycle.py 800 1200 1.0   # 步数 速度(步/s) 间隔(s)
    Ctrl+C 停止（停之前会保留当前位置）
"""
import socket
import sys
import time

HOST = "192.168.1.101"
PORT = 8889
OP_REL, OP_EN, OP_STATUS = 0x10, 0x12, 0x14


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


class Conn:
    def __init__(self, host=HOST, port=PORT):
        self.s = socket.create_connection((host, port), timeout=4)
        self.s.settimeout(0.2)
        self.buf = bytearray()
        self.buf = bytearray()

    def read_lines(self, secs: float):
        lines = []
        end = time.time() + secs
        while time.time() < end:
            try:
                d = self.s.recv(8192)
            except socket.timeout:
                continue
            if not d:
                break
            self.buf += d
            while True:
                i = self.buf.find(b"#STEP")
                if i < 0:
                    self.buf = self.buf[-16:]
                    break
                j = self.buf.find(b"\n", i)
                if j < 0:
                    self.buf = self.buf[i:]
                    break
                lines.append(self.buf[i:j].decode("ascii", "replace").strip())
                del self.buf[: j + 1]
        return lines

    def send(self, op, value=0, speed=0):
        self.s.sendall(frame(op, value, speed))

    def wait_for(self, word: str, timeout: float):
        end = time.time() + timeout
        while time.time() < end:
            for l in self.read_lines(0.3):
                if word in l:
                    return l
        return None

    def pause_drain(self, secs: float):
        """空转 secs 秒，同时把 socket 里堆积的雷达数据读掉，避免对方发送缓冲塞满。"""
        end = time.time() + secs
        while time.time() < end:
            self.read_lines(min(0.2, max(0.01, end - time.time())))
        return


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 800
    speed = int(sys.argv[2]) if len(sys.argv) > 2 else 1000
    pause = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0

    c = Conn()
    print(f"连接 OK {HOST}:{PORT}  步数={n} ({n / 3200 * 360:.1f}°) 速度={speed} 步/s 间隔={pause}s")
    c.send(OP_EN, 1)
    print("enable:", c.wait_for("en=", 1.0))
    k = 0
    try:
        while True:
            k += 1
            for sign, tag in ((+1, "→"), (-1, "←")):
                c.send(OP_REL, sign * n, speed)
                done = c.wait_for("done", max(3.0, n / speed + 2.0))
                print(f"[{k}] {tag} {sign * n:+d} 步: {done or '超时没等到 done'}", flush=True)
                c.pause_drain(pause)
    except KeyboardInterrupt:
        print("\n停止")


if __name__ == "__main__":
    main()
