#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手动测试 ESP32-C3 上的步进电机（经 WiFi 桥 192.168.1.101:8889）

用法:
    python stepper_test.py                # 使能 + 正转 400 步 + 查状态
    python stepper_test.py 800 800        # 转 800 步 @ 800 步/s
    python stepper_test.py -400 800       # 反转 400 步
    python stepper_test.py 0 0 status     # 只查状态
    python stepper_test.py 0 0 zero       # 位置归零

控制帧（8 字节，与雷达帧同长）:
    F0 <op> <int32 LE value> <speed/25> <crc8>
    op: 0x10 相对移动  0x11 绝对移动  0x12 使能(1/0)  0x13 设零点  0x14 查状态
"""
import socket
import sys
import time

HOST = "192.168.1.101"
PORT = 8889

OP_REL, OP_ABS, OP_EN, OP_ZERO, OP_STATUS = 0x10, 0x11, 0x12, 0x13, 0x14


def crc8_bits(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def frame(op: int, value: int = 0, speed: int = 0) -> bytes:
    b = bytearray([0xF0, op]) + int(value).to_bytes(4, "little", signed=True)
    b.append(0 if speed <= 0 else max(1, min(255, round(speed / 25))))
    b.append(crc8_bits(bytes(b)))
    return bytes(b)


class Conn:
    def __init__(self, host=HOST, port=PORT):
        self.s = socket.create_connection((host, port), timeout=4)
        self.s.settimeout(0.2)
        self.buf = bytearray()

    def read_lines(self, secs: float):
        """读 secs 秒内的 #STEP 文本行（雷达二进制流中穿插的 ASCII 状态）。"""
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
                    self.buf = self.buf[-16:]      # 只保留可能的半截
                    break
                j = self.buf.find(b"\n", i)
                if j < 0:
                    self.buf = self.buf[i:]
                    break
                lines.append(self.buf[i:j].decode("ascii", "replace").strip())
                del self.buf[: j + 1]
        return lines

    def cmd(self, op, value=0, speed=0, wait=0.25):
        self.s.sendall(frame(op, value, speed))
        return self.read_lines(wait)

    def wait_done(self, timeout=20.0):
        lines, end = [], time.time() + timeout
        while time.time() < end:
            for l in self.read_lines(0.3):
                print("  <", l)
                lines.append(l)
                if "done" in l:
                    return l
        return None


def main():
    args = [a for a in sys.argv[1:]]
    steps = int(args[0]) if len(args) > 0 and args[0].lstrip("-").isdigit() else 400
    speed = int(args[1]) if len(args) > 1 and args[1].isdigit() else 800
    mode = args[2] if len(args) > 2 else ("status" if (len(args) > 0 and args[0] == "0" and speed == 0) else "move")

    c = Conn()
    print("连接 OK", HOST, PORT)
    print("status:", c.cmd(OP_STATUS))          # 会顺带把旧 buffer 清掉

    if mode == "status":
        return
    if mode == "zero":
        print("zero:", c.cmd(OP_ZERO))
        return

    print("enable:", c.cmd(OP_EN, 1))
    print(f"move {steps} steps @ {speed} steps/s ...")
    print("  ->", c.cmd(OP_REL, steps, speed, wait=0.3))
    t0 = time.time()
    done = c.wait_done()
    print("done" if done else "TIMEOUT", f"{time.time() - t0:.2f}s")
    print("status:", c.cmd(OP_STATUS))


if __name__ == "__main__":
    main()
