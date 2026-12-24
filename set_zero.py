#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""零度基准设定（交互式）

做什么：让你手动把云台转到想要的物理朝向，然后把「当前位置」定义为 yaw = 0，
        并把 AS5600 的绝对计数写进 enc_zero.json —— 之后的扫描都会自动回到这个基准零度
        （scan_low 开机读 ENC_ZERO，先转回基准位再清零）。

用法：  .venv/Scripts/python.exe set_zero.py

命令（输入后回车）：
  show           显示当前编码器读数 / 状态 / 相对基准角
  goto <deg>     走到相对基准的 <deg>°（例: goto -90）
  move <deg>     相对当前位置转 <deg>°（正=正向，例: move 10）
  speed <dps>    平台步进速度 步/s（默认 300，范围 10..1500）
  zero           把「当前位置」定义为 yaw = 0（写 enc_zero.json，会问确认）
  clear          删掉基准（以后每次扫描按开机位置 OP_ZERO 为准）
  q              退出（电机保持）
"""
import json
import socket
import sys
import time
from datetime import datetime
from pathlib import Path

import scan_low as S

HOST, PORT = "192.168.1.101", 8889
ZERO_FILE = Path(__file__).with_name("enc_zero.json")
STEPS_PER_DEG = 3200.0 / 360.0


def load_zero():
    if not ZERO_FILE.exists():
        return None
    try:
        j = json.loads(ZERO_FILE.read_text(encoding="utf-8"))
        return int(j["raw_zero"])
    except Exception as e:
        print("读 enc_zero.json 失败:", e)
        return None


class Bridge:
    def __init__(self):
        self.s = socket.socket()
        self.s.settimeout(0.05)
        self.s.connect((HOST, PORT))
        self.buf = b""
        self.enc = None      # (raw, status, ok)
        self.done_flag = False
        self.s.sendall(S.START_CMD)   # 雷达起转（固件的 #ENC 依赖雷达数据流）

    def pump(self, dur):
        """读 dur 秒，更新 self.enc；返回期间是否有 #STEP done"""
        end = time.time() + dur
        done = False
        while time.time() < end:
            try:
                self.buf += self.s.recv(4096)
            except socket.timeout:
                continue
            while True:
                i1, i2 = self.buf.find(b"#ENC "), self.buf.find(b"#STEP")
                if i1 < 0 and i2 < 0:
                    self.buf = self.buf[-64:]
                    break
                i = min(x for x in (i1, i2) if x >= 0)
                j = self.buf.find(b"\n", i)
                if j < 0:
                    break
                line = self.buf[i:j].decode("ascii", "replace").strip()
                self.buf = self.buf[j + 1:]
                if line.startswith("#ENC"):
                    f = line.split()
                    if len(f) >= 4:
                        try:
                            self.enc = (int(f[1]), int(f[2]), int(f[3]))
                        except ValueError:
                            pass
                elif "done" in line:
                    done = True
        return done

    def send(self, b):
        self.s.sendall(b)

    def wait_done(self, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.pump(0.1):
                return True
        return False

    def yaw_rel(self, raw_zero):
        raw = self.enc[0]
        d = ((raw - raw_zero + 2048) % 4096) - 2048
        return d * 360.0 / 4096.0

    def raw_deg(self):
        return self.enc[0] * 360.0 / 4096.0


def fmt_status(st):
    md, ml, mh = (st >> 5) & 1, (st >> 4) & 1, (st >> 3) & 1
    return "MD=%d ML=%d MH=%d" % (md, ml, mh)


def main():
    b = Bridge()
    b.send(S.stepper_frame(S.OP_EN, 1))
    b.pump(0.5)
    raw_zero = load_zero()
    speed = 300.0

    def show():
        if not b.enc:
            print("  没有 #ENC 读数（编码器没接上/固件没跑）")
            return
        raw, st, ok = b.enc
        line = "  enc raw=%4d (%7.2f°)  status=0x%02X (%s) ok=%d" % (raw, b.raw_deg(), st, fmt_status(st), ok)
        if raw_zero is not None:
            line += "  → 相对基准 %+7.2f°" % b.yaw_rel(raw_zero)
        print(line)

    print(__doc__)
    print("已连接 %s:%d，电机使能。当前：" % (HOST, PORT))
    show()
    if raw_zero is None:
        print("  （还没有编码器零度基准：先转到你想要的朝向，再输入 zero）")
    else:
        print("  基准 raw_zero=%d" % raw_zero)

    while True:
        try:
            cmd = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not cmd:
            continue
        p = cmd.split()
        c0 = p[0].lower()
        if c0 in ("q", "quit", "exit"):
            break
        if c0 in ("show", "s"):
            b.pump(0.3)
            show()
        elif c0 == "speed":
            try:
                speed = max(10.0, min(1500.0, float(p[1])))
                print("  速度 = %.0f 步/s" % speed)
            except (IndexError, ValueError):
                print("  用法: speed <步/s>")
        elif c0 in ("move", "m"):
            try:
                deg = float(p[1])
            except (IndexError, ValueError):
                print("  用法: move <deg>")
                continue
            b.send(S.stepper_frame(S.OP_REL, int(round(deg * STEPS_PER_DEG)), speed))
            if b.wait_done():
                b.pump(0.3)
                print("  转了 %+.1f° →" % deg)
                show()
            else:
                print("  超时（没收到 #STEP done）")
        elif c0 == "goto":
            try:
                tgt = float(p[1])
            except (IndexError, ValueError):
                print("  用法: goto <deg>")
                continue
            if raw_zero is None:
                print("  还没有基准，先 zero 一次")
                continue
            b.pump(0.3)
            cur = b.yaw_rel(raw_zero)
            b.send(S.stepper_frame(S.OP_REL, int(round((tgt - cur) * STEPS_PER_DEG)), speed))
            if b.wait_done():
                b.pump(0.3)
                print("  goto %+.1f°（实际到 %+.2f°）" % (tgt, b.yaw_rel(raw_zero)))
            else:
                print("  超时（没收到 #STEP done）")
        elif c0 == "zero":
            b.pump(0.3)
            if not b.enc:
                print("  没有编码器读数，不能设基准")
                continue
            raw, st, ok = b.enc
            print("  当前 enc raw=%d (%.2f°)，基准将写死在这个位置。" % (raw, b.raw_deg()))
            ans = input("  确认把这里定义为 yaw=0？(y/N) ").strip().lower()
            if ans != "y":
                print("  取消")
                continue
            b.send(S.stepper_frame(S.OP_ZERO))         # 固件步数坐标也归零
            json.dump(dict(raw_zero=int(raw), status=int(st), set_at=datetime.now().isoformat(timespec="seconds")),
                      open(ZERO_FILE, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
            raw_zero = int(raw)
            print("  ✓ 已写入 %s（raw_zero=%d）。之后 scan_low 会自动回到这里当 0°" % (ZERO_FILE.name, raw_zero))
        elif c0 == "clear":
            if ZERO_FILE.exists():
                ZERO_FILE.unlink()
                raw_zero = None
                print("  已删除基准（恢复按开机位置为准）")
            else:
                print("  本来就没有基准")
        elif c0 == "help":
            print(__doc__)
        else:
            print("  不认识的命令:", cmd, "（help 看说明）")

    b.send(S.stepper_frame(S.OP_EN, 0))
    print("已退出（电机已关励磁，保持原地）")


if __name__ == "__main__":
    main()
