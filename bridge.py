#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LD / STL 兼容 360° ToF 雷达 桥接服务

- 打开串口 (默认 COM7, 自动探测 230400 / 921600)，必要时发送启动命令 54 A0 04 00 00 00 00 5E
- 解析 47 字节帧 (0x54 0x2C, 12 点/帧, CRC8 poly 0x4D)
- HTTP 127.0.0.1:8777 提供 web/index.html
- WebSocket 127.0.0.1:8778 实时推送点云 / 统计 / 原始字节计数

用法:
    python bridge.py --port COM7 --baud auto --http 8777 --ws 8778
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import socket
import threading
import time
from pathlib import Path

import serial
from websockets.asyncio.server import serve as ws_serve

HERE = Path(__file__).resolve().parent
WEB_DIR = HERE / "web"

FRAME_LEN = 47
START_CMD = bytes([0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E])
STOP_CMD = bytes([0x54, 0xA1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x4A])
BAUD_CANDIDATES = (230400, 921600, 460800, 115200, 1500000)

CRC_TABLE = [
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8,
]
assert len(CRC_TABLE) == 256


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xFF]
    return c


def make_speed_cmd(dps: int) -> bytes:
    """A2 设转速: 54 A2 04 <deg/s 小端 2B> 00 00 <crc>."""
    dps = max(120, min(4000, int(dps)))
    b = bytearray([0x54, 0xA2, 0x04]) + dps.to_bytes(2, "little") + b"\x00\x00"
    b.append(crc8(bytes(b)))
    return bytes(b)


# ---- ESP32 步进电机控制帧（8 字节，与雷达指令帧同长，0xF0 开头）----
STEPS_PER_REV = 3200        # 1/16 细分 (MS1/MS2=3V3)
OP_REL, OP_ABS, OP_EN, OP_ZERO, OP_STATUS = 0x10, 0x11, 0x12, 0x13, 0x14


def stepper_frame(op: int, value: int = 0, speed: int = 0) -> bytes:
    b = bytearray([0xF0, op]) + int(value).to_bytes(4, "little", signed=True)
    b.append(0 if speed <= 0 else max(1, min(255, round(speed / 5))))   # 固件 3 起 speed 字节 ×5 步/s（原 ×25）
    b.append(crc8(bytes(b)))
    return bytes(b)


class Hub:
    """串口解析状态 + 每个 WS 客户端各自的点队列（多页面同时开也不会互相抢点）。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.pending: list[list[int]] = []   # [[angle*100, dist, conf], ...] 仅给自检用
        self.subs: list = []                 # 每个 WS 连接的 deque
        self.speed = 0
        self.frames = 0
        self.crc_err = 0
        self.bytes = 0
        self.port_name = ""
        self.baud = 0
        self.state = "init"
        self.msg = ""
        self.motor = None                    # "run" | "stop" | None
        self.dps_set = None                  # 最近一次设置的转速（deg/s）
        self.msg_subs: list = []             # 每个 WS 连接的 out-of-band 消息队列（扫描状态等）
        self.scanner = None                  # 正在进行的 Scanner
        self._buf = bytearray()

    def push_info(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)

    def broadcast(self, obj: dict):
        """把一条 JSON 消息发给所有 WS 客户端（由 ws sender 取出发送）。"""
        with self.lock:
            print(f"[bc] {obj.get('type')} -> {len(self.msg_subs)} queues", flush=True)
            for q in self.msg_subs:
                q.append(obj)

    def feed(self, chunk: bytes):
        """流式喂数据，自带跨 chunk 帧对齐。"""
        self.bytes += len(chunk)
        self._buf += chunk
        raw = self._buf
        i = 0
        n = len(raw)
        pts = []
        while i + FRAME_LEN <= n:
            if raw[i] != 0x54 or raw[i + 1] != 0x2C:
                i += 1
                continue
            if crc8(raw[i:i + FRAME_LEN - 1]) != raw[i + FRAME_LEN - 1]:
                self.crc_err += 1
                i += 1
                continue
            speed = raw[i + 2] | (raw[i + 3] << 8)
            start = (raw[i + 4] | (raw[i + 5] << 8)) / 100.0
            end = (raw[i + 42] | (raw[i + 43] << 8)) / 100.0
            span = end - start
            if span < 0:
                span += 360.0
            step = span / 11.0
            for k in range(12):
                o = i + 6 + k * 3
                d = raw[o] | (raw[o + 1] << 8)
                c = raw[o + 2]
                a = (start + step * k) % 360.0
                pts.append([round(a * 100), d, c])
            self.frames += 1
            self.speed = speed
            i += FRAME_LEN
        del raw[:i]
        if len(raw) > FRAME_LEN * 64:      # 长时间对不上帧头，丢弃积压
            del raw[:]
        if pts:
            with self.lock:
                self.pending.extend(pts)
                if len(self.pending) > 20000:
                    del self.pending[: len(self.pending) - 20000]
                for q in self.subs:            # 每个 WS 客户端各存一份
                    q.extend(pts)

    def snapshot(self):
        with self.lock:
            pts = self.pending
            self.pending = []
            return {
                "type": "data",
                "t": int(time.time() * 1000),
                "speed": self.speed,
                "frames": self.frames,
                "crc": self.crc_err,
                "bytes": self.bytes,
                "pts": pts,
            }


def autodetect_port() -> str | None:
    """端口选 'auto' 时按 VID 优先级挑：ESP32(303a) > DAPLink(0d28) > CH340/CP2102/FT232。"""
    try:
        from serial.tools import list_ports
    except Exception:
        return None
    cands = list(list_ports.comports())
    for vid in (0x303A, 0x0D28, 0x1A86, 0x10C4, 0x0403):
        for p in cands:
            if p.vid == vid:
                return p.device
    return None


class Reader(threading.Thread):
    def __init__(self, hub: Hub, port: str, baud: int, send_start: bool = True, auto_baud: bool = False):
        super().__init__(daemon=True)
        self.hub = hub
        self.port = port
        self.port_resolved = None if port.lower() == "auto" else port
        self.baud = baud
        self.auto_baud = auto_baud
        self.send_start = send_start
        self.stop_evt = threading.Event()
        self.ser: serial.Serial | None = None
        self._buf = bytearray()

    def _open(self) -> serial.Serial:
        # 两步打开：先设 dtr/rts=False 再 open，避免一打开就触发 ESP32 USB-Serial-JTAG 复位/进下载模式
        s = serial.Serial()
        s.port = self.port_resolved
        s.baudrate = self.baud
        s.timeout = 0.05
        try:
            s.dtr = False
            s.rts = False
        except Exception:
            pass
        s.open()
        try:
            s.setDTR(False)
            s.setRTS(False)
        except Exception:
            pass
        s.reset_input_buffer()
        return s

    def _probe_baud(self) -> int:
        """逐个波特率试，找到能出合法帧的那个。"""
        best = self.baud or BAUD_CANDIDATES[0]
        cands = tuple(b for b in BAUD_CANDIDATES if b != self.baud)
        for baud in ((self.baud,) if self.baud else ()) + cands:
            self.hub.push_info(state="probe", baud=baud, msg=f"探测波特率 {baud}")
            try:
                s = serial.Serial(self.port_resolved, baud, timeout=0.1)
            except Exception as e:
                self.hub.push_info(state="error", msg=f"打开 {self.port_resolved} 失败: {e}")
                raise
            s.reset_input_buffer()
            if self.send_start:
                try:
                    s.write(START_CMD)
                    s.flush()
                except Exception:
                    pass
            t0 = time.time()
            raw = b""
            while time.time() - t0 < 1.5 and len(raw) < 40000:
                raw += s.read(4096)
            s.close()
            if self._valid_frames(raw) > 0:
                return baud
        return best

    @staticmethod
    def _valid_frames(raw: bytes) -> int:
        cnt = 0
        i = 0
        while i + FRAME_LEN <= len(raw):
            if raw[i] == 0x54 and raw[i + 1] == 0x2C and crc8(raw[i:i + FRAME_LEN - 1]) == raw[i + FRAME_LEN - 1]:
                cnt += 1
                i += FRAME_LEN
            else:
                i += 1
        return cnt

    def run(self):
        """串口断开/未插入时每 2 秒重试，直到 stop_evt。"""
        while not self.stop_evt.is_set():
            self._session()
            if self.stop_evt.is_set():
                break
            self.hub.push_info(state="waiting", msg=f"等待 {self.port_resolved or self.port} 重新连接…（未插入或串口被占用）")
            self.stop_evt.wait(2.0)

    def _session(self):
        try:
            if self.port.lower() == "auto":
                p = autodetect_port()
                if not p:
                    self.hub.push_info(state="waiting", msg="没找到 USB 串口设备（ESP32 / CH340）…")
                    return
                self.port_resolved = p
            if self.auto_baud:
                try:
                    self.baud = self._probe_baud()
                except Exception as e:
                    self.hub.push_info(state="error", msg=str(e))
                    return
            self.hub.push_info(state="open", baud=self.baud, port_name=self.port_resolved.lower(),
                               msg=f"{self.port_resolved} @ {self.baud}")
            self.ser = self._open()
            if self.send_start:
                time.sleep(0.2)
                try:
                    self.ser.write(START_CMD)
                    self.ser.flush()
                except Exception:
                    pass
                self.hub.push_info(state="run", msg=f"{self.port_resolved} @ {self.baud} · 已发送启动命令", motor="run")
            else:
                self.hub.push_info(state="run", msg=f"{self.port_resolved} @ {self.baud}")
            while not self.stop_evt.is_set():
                chunk = self.ser.read(4096)
                if not chunk:
                    # 心跳: 通知前端还在读 (0 字节也算)
                    continue
                self.hub.feed(chunk)
        except Exception as e:
            self.hub.push_info(state="error", msg=f"串口错误: {e}")
        finally:
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
            if self.hub.state != "error":
                self.hub.push_info(state="closed", msg="串口已关闭")


class TcpLink:
    """TCP 套接字包装成和 pyserial 一样的 write/flush/close 接口，供 ws_handler 的指令透传用。"""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self._lock = threading.Lock()

    def write(self, data: bytes) -> int:
        with self._lock:
            self.sock.sendall(data)
        return len(data)

    def flush(self):
        pass

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


class NetReader(threading.Thread):
    """WiFi 桥（ESP32 TCP 8889）读取器：行为同 Reader，断了每 2 秒重连。"""

    def __init__(self, hub: Hub, host: str, port: int, send_start: bool = True):
        super().__init__(daemon=True)
        self.hub = hub
        self.host = host
        self.port = port
        self.send_start = send_start
        self.stop_evt = threading.Event()
        self.ser: TcpLink | None = None
        self.name_str = f"{host}:{port}"
        self._txtbuf = bytearray()          # 从数据流里剥离出来的 ASCII 行（#STEP …）缓存
        self._notes: list[str] = []
        self._notes_lock = threading.Lock()

    def take_notes(self):
        """取出并清空已收到的 #STEP 文本行。"""
        with self._notes_lock:
            out = self._notes
            self._notes = []
            return out

    def _on_chunk(self, chunk: bytes):
        """把雷达二进制流喂给 hub；夹在中间以 #STEP 开头的 ASCII 行截下来放进 notes。"""
        self._txtbuf += chunk
        while True:
            i = self._txtbuf.find(b"#STEP")
            if i < 0:
                if self._txtbuf:
                    self.hub.feed(bytes(self._txtbuf))
                    self._txtbuf.clear()
                return
            if i > 0:
                self.hub.feed(bytes(self._txtbuf[:i]))
                del self._txtbuf[:i]
            j = self._txtbuf.find(b"\n")
            if j < 0:
                return                       # 行还没收全
            line = self._txtbuf[:j].decode("ascii", "replace").strip()
            del self._txtbuf[: j + 1]
            with self._notes_lock:
                self._notes.append(line)
                if len(self._notes) > 100:
                    del self._notes[:50]

    def run(self):
        while not self.stop_evt.is_set():
            sock = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=3)
                sock.settimeout(0.5)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                # 开 keepalive：ESP 掉线/重启后旧的半开连接不会永远“看起来还在”
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                if hasattr(socket, "SIO_KEEPALIVE_VALS"):
                    sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 3000, 1000))
                self.ser = TcpLink(sock)
                self.hub.push_info(state="run", port_name=self.name_str, baud=230400,
                                   msg=f"{self.name_str} · WiFi 已连接", motor="run")
                if self.send_start:
                    try:
                        self.ser.write(START_CMD)
                    except Exception:
                        pass
                while not self.stop_evt.is_set():
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError("对端关闭连接")
                    self._on_chunk(chunk)
            except Exception as e:
                self.hub.push_info(state="waiting", msg=f"连接 {self.name_str} 失败: {e} · 重试中…")
            finally:
                try:
                    if sock:
                        sock.close()
                except Exception:
                    pass
                self.ser = None
            self.stop_evt.wait(2.0)


class Scanner(threading.Thread):
    """自动扫描：以起始位置为 0°，步进绝对角度逐站转动，停稳后采 revs 圈雷达数据，
    按 0.5° 分箱跨圈取中位数（或全量 all），把每站切片推给前端并最终导出 PLY。"""

    def __init__(self, hub: Hub, reader, start=-90.0, end=90.0, step=15.0, revs=3,
                 mode="median", settle=0.30, speed=600, roll=180.0, mount_h=90.0, cw=True):
        super().__init__(daemon=True)
        self.hub = hub
        self.reader = reader
        self.a0, self.a1, self.step = float(start), float(end), float(step)
        self.revs = max(1, int(revs))
        self.mode = mode if mode in ("median", "all") else "median"
        self.settle = float(settle)
        self.speed = int(speed)
        self.roll = float(roll)
        self.mount_h = float(mount_h)
        self.cw = bool(cw)
        self.stop_evt = threading.Event()
        self.q = None
        self.angles: list[float] = []
        self.result: list[tuple[float, list]] = []
        self.done_idx = 0
        self.err = None

    def _aggregate(self, pts):
        """median: 0.5° 分箱跨圈取距离中位数；all: 原样返回所有点"""
        if self.mode == "all":
            return [list(p) for p in pts]
        bins: dict[int, list] = {}
        for a100, d, c in pts:
            b = int(round((a100 % 36000) / 50.0)) % 720      # 0.5° / 格
            bins.setdefault(b, []).append((d, c))
        out = []
        for b in sorted(bins):
            arr = bins[b]
            ds = sorted(x[0] for x in arr)
            cs = sorted(x[1] for x in arr)
            out.append([int(b * 50), int(ds[len(ds) // 2]), int(cs[len(cs) // 2])])
        return out

    def _to_xyz(self, a100, d, yaw_deg):
        """雷达局部角 + 云台方位角 → 世界坐标 (mm)，与前端 sliceWorld 一致的约定"""
        ang = math.radians((a100 / 100.0) * (1 if self.cw else -1) + self.roll)
        x0 = d * math.cos(ang)
        z0 = self.mount_h + d * math.sin(ang)
        yw = math.radians(-yaw_deg)          # 与前端一致：步进正方向 → 世界 × 轴取镜像
        return x0 * math.cos(yw), x0 * math.sin(yw), z0

    def _write_ply(self):
        scans = HERE / "scans"
        scans.mkdir(exist_ok=True)
        path = scans / time.strftime("scan_%Y%m%d_%H%M%S.ply")
        n = sum(len(agg) for _, agg in self.result)
        with open(path, "w", encoding="ascii") as f:
            f.write("ply\nformat ascii 1.0\n")
            f.write("comment LD/STL lidar spherical scan, units=mm, z=up\n")
            f.write(f"element vertex {n}\n")
            f.write("property float x\nproperty float y\nproperty float z\n")
            f.write("property float dist\nproperty float yaw\nproperty float elev\n")
            f.write("end_header\n")
            for yaw, agg in self.result:
                for a100, d, c in agg:
                    x, y, z = self._to_xyz(a100, d, yaw)
                    f.write(f"{x:.1f} {y:.1f} {z:.1f} {d} {yaw:.1f} {a100 / 100:.1f}\n")
        return path, n

    def run(self):
        try:
            self._run()
        except Exception as e:
            self.err = str(e)
            self.stop_evt.set()
            self.hub.broadcast({"type": "scan_state", "running": False, "error": str(e)})
            self.hub.push_info(msg=f"扫描出错: {e}")
        finally:
            if self.q is not None:
                with self.hub.lock:
                    self.hub.subs[:] = [x for x in self.hub.subs if x is not self.q]
            self.hub.broadcast({"type": "scan_state", "running": False,
                                "idx": self.done_idx, "total": len(self.angles),
                                "phase": "error" if self.err else ("stopped" if self.stop_evt.is_set() else "done"),
                                "msg": self.err or ("已停止" if self.stop_evt.is_set() else "扫描完成")})

    def _run(self):
        from collections import deque as _deque
        if not self._send(OP_EN, 1):
            raise RuntimeError("步进通道未就绪（WiFi 桥没连上？）")
        self.q = _deque(maxlen=30000)
        with self.hub.lock:
            self.hub.subs.append(self.q)
        self._send(OP_ZERO)                # 起始位置 = 0°
        time.sleep(0.1)
        self.angles = self._angles()
        total = len(self.angles)
        self.result = []
        self._send(OP_EN, 1)
        for i, yaw in enumerate(self.angles):
            if self.stop_evt.is_set():
                break
            self.done_idx = i
            self.hub.broadcast({"type": "scan_state", "running": True, "idx": i, "total": total,
                                "yaw": yaw, "phase": "move"})
            steps = round(yaw * STEPS_PER_REV / 360.0)
            if not self._move(steps):
                if self.stop_evt.is_set():
                    break
                raise RuntimeError(f"移动到 {yaw}° 超时（没收到 #STEP done）")
            t0 = time.time()
            while time.time() - t0 < self.settle and not self.stop_evt.is_set():
                time.sleep(0.01)
            self.hub.broadcast({"type": "scan_state", "running": True, "idx": i, "total": total,
                                "yaw": yaw, "phase": "collect"})
            pts = self._collect()
            agg = self._aggregate(pts)
            self.result.append((yaw, agg))
            for k in range(0, len(agg), 1500):
                self.hub.broadcast({"type": "scan_slice", "yaw": yaw, "idx": i,
                                    "pts": agg[k:k + 1500], "last": k + 1500 >= len(agg)})
            self.hub.broadcast({"type": "scan_state", "running": True, "idx": i, "total": total,
                                "yaw": yaw, "phase": "slice", "n": len(agg), "raw": len(pts)})
            self.done_idx = i + 1
        if not self.stop_evt.is_set():
            self.hub.broadcast({"type": "scan_state", "running": True, "idx": total, "total": total,
                                "yaw": 0.0, "phase": "return"})
            self._move(0)                  # 回到 0°
            self._send(OP_EN, 0)
            path, n = self._write_ply()
            self.hub.broadcast({"type": "scan_done", "file": str(path), "points": n,
                                "stations": total, "mode": self.mode})
            self.hub.push_info(msg=f"扫描完成: {n} 点 → {path}")

    def _send(self, op, value=0, speed=0):
        ser = getattr(self.reader, "ser", None)
        if ser is None:
            return False
        try:
            ser.write(stepper_frame(op, value, speed))
            return True
        except Exception:
            return False

    def _wait_note(self, word, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.stop_evt.is_set():
                return False
            for ln in self.reader.take_notes():
                if word in ln:
                    return True
            time.sleep(0.02)
        return False

    def _move(self, target_steps):
        self._send(OP_ABS, int(target_steps), self.speed)
        return self._wait_note("done", 25.0)

    def _collect(self):
        """采 revs 整圈（按角度回绕判圈），返回 [[a100, dist, conf], ...]"""
        q = self.q
        with self.hub.lock:
            q.clear()
        wraps = 0
        prev = None
        pts = []
        t0 = time.time()
        timeout = 0.6 + self.revs * 0.30
        while wraps < self.revs and time.time() - t0 < timeout and not self.stop_evt.is_set():
            time.sleep(0.02)
            with self.hub.lock:
                got = list(q)
                q.clear()
            for a100, d, c in got:
                a = a100 / 100.0
                if prev is not None and a < prev - 180.0:
                    wraps += 1
                    if wraps >= self.revs:
                        pts.append((a100, d, c))
                        break
                prev = a
                pts.append((a100, d, c))
        return pts

    def _angles(self):
        out = []
        if self.step <= 0:
            return [self.a0]
        n = int(round((self.a1 - self.a0) / self.step))
        for k in range(n + 1):
            out.append(round(self.a0 + k * self.step, 3))
        return out


class FakeReader(threading.Thread):
    """无硬件自测: 生成合法 LD 帧 (小房间 + 柱子)，走和真实串口完全一样的解析路径。"""

    def __init__(self, hub: Hub):
        super().__init__(daemon=True)
        self.hub = hub
        self.stop_evt = threading.Event()
        self.ser = None
        self.angle = 0.0

    def run(self):
        import math, struct, random
        self.hub.push_info(state="run", baud=230400, port_name="fake",
                           msg="FAKE 虚拟雷达 · 420rpm 950 点/圈", motor="run")
        room_w, room_h, px, py, pr = 4400.0, 3200.0, -1300.0, 800.0, 260.0
        t0 = time.time()
        sent = 0
        while not self.stop_evt.is_set():
            # 每帧 12 点, 0.8°/点
            start = self.angle
            dists = []
            for k in range(12):
                a = (start + k * 0.8) % 360.0
                rad = math.radians(a)
                dx, dy = math.sin(rad), math.cos(rad)
                tmin = 1e9
                if abs(dx) > 1e-9:
                    for tx in (room_w / 2 / dx, -room_w / 2 / dx):
                        if tx > 0 and abs(dy * tx) <= room_h / 2:
                            tmin = min(tmin, tx)
                if abs(dy) > 1e-9:
                    for ty in (room_h / 2 / dy, -room_h / 2 / dy):
                        if ty > 0 and abs(dx * ty) <= room_w / 2:
                            tmin = min(tmin, ty)
                d = tmin
                vx, vy = px, py
                proj = vx * dx + vy * dy
                perp2 = vx * vx + vy * vy - proj * proj
                if proj > 0 and perp2 < pr * pr:
                    hit = proj - math.sqrt(pr * pr - perp2)
                    if hit > 0:
                        d = min(d, hit)
                d = max(30.0, d + random.uniform(-10, 10))
                dists.append(int(min(d, 12000)))
            end = (start + 11 * 0.8) % 360.0
            b = bytearray(47)
            b[0] = 0x54; b[1] = 0x2C
            b[2:4] = struct.pack("<H", 2518)
            b[4:6] = struct.pack("<H", int(start * 100) % 36000)
            for k in range(12):
                b[6 + k * 3: 6 + k * 3 + 3] = struct.pack("<HB", dists[k], 200)
            b[42:44] = struct.pack("<H", int(end * 100) % 36000)
            b[44:46] = struct.pack("<H", int((time.time() - t0) * 1000) & 0xFFFF)
            b[46] = crc8(bytes(b[:46]))
            self.hub.feed(bytes(b))
            self.angle = (start + 12 * 0.8) % 360.0
            sent += 1
            # 356 帧/s
            target = t0 + sent / 356.0
            dt = target - time.time()
            if dt > 0:
                time.sleep(dt)


async def ws_handler(websocket, hub: Hub, reader: Reader | None):
    from collections import deque
    q: deque = deque(maxlen=6000)          # 每个连接独立队列
    mq: deque = deque()                    # out-of-band 消息（扫描状态/切片）
    with hub.lock:
        hub.subs.append(q)
        hub.msg_subs.append(mq)
        print(f"[ws] open: subs={len(hub.subs)} msg_subs={len(hub.msg_subs)}", flush=True)

    def write_cmd(cmd: bytes, motor_state: str | None = None):
        """把指令写进串口（Reader 的 ser 可能为空：设备没插好）。"""
        ser = getattr(reader, "ser", None)
        if ser is None:
            return False
        try:
            ser.write(cmd)
            ser.flush()
            if motor_state is not None:
                hub.push_info(motor=motor_state)
            return True
        except Exception as e:
            hub.push_info(msg=f"写串口失败: {e}")
            return False

    async def sender():
        while True:
            await asyncio.sleep(0.03)
            with hub.lock:
                batch = list(q)
                q.clear()
                info = {
                    "type": "info",
                    "state": hub.state, "msg": hub.msg, "port": hub.port_name, "baud": hub.baud,
                    "frames": hub.frames, "crc": hub.crc_err, "bytes": hub.bytes,
                    "speed": hub.speed, "has_hw": reader is not None, "motor": hub.motor,
                    "dps_set": hub.dps_set,
                }
            await websocket.send(json.dumps(info, separators=(",", ":")))
            if batch:
                await websocket.send(json.dumps(
                    {"type": "data", "t": int(time.time() * 1000), "pts": batch},
                    separators=(",", ":")))
            while mq:
                try:
                    extra = mq.popleft()
                except Exception:
                    break
                await websocket.send(json.dumps(extra, separators=(",", ":")))

    async def receiver():
        async for msg in websocket:
            try:
                m = json.loads(msg)
            except Exception:
                continue
            cmd = m.get("cmd")
            if cmd == "start":
                dps = m.get("dps")
                if isinstance(dps, (int, float)) and 120 <= dps <= 4000:
                    write_cmd(make_speed_cmd(int(dps)))      # 先设转速再启动
                    hub.push_info(dps_set=int(dps))
                ok = write_cmd(START_CMD, "run")
                hub.push_info(msg=(f"{hub.port_name.upper()} @ {hub.baud} · 已启动电机"
                                   + (f" · {int(dps)/6:.0f} rpm" if isinstance(dps, (int, float)) else "")
                                   if ok else "串口还没就绪，无法启动电机"))
            elif cmd == "stop":
                ok = write_cmd(STOP_CMD, "stop")
                hub.push_info(msg=(f"{hub.port_name.upper()} @ {hub.baud} · 已暂停电机"
                                   if ok else "串口还没就绪，无法暂停电机"))
            elif cmd == "speed":
                dps = m.get("dps")
                if not isinstance(dps, (int, float)) or not (120 <= dps <= 4000):
                    continue
                ok = write_cmd(make_speed_cmd(int(dps)))
                if ok:
                    hub.push_info(dps_set=int(dps))
                hub.push_info(msg=(f"{hub.port_name.upper()} · 转速设为 {int(dps)} °/s（{int(dps)/6:.0f} rpm）"
                                   if ok else "串口还没就绪，无法设转速"))
            elif cmd == "scan_start":
                cur = hub.scanner
                if getattr(reader, "ser", None) is None:
                    hub.push_info(msg="步进通道未就绪，无法开始扫描")
                elif cur is not None and cur.is_alive():
                    hub.push_info(msg="扫描还在进行中")
                else:
                    sc = Scanner(hub, reader,
                                 start=m.get("start", -90), end=m.get("end", 90), step=m.get("step", 15),
                                 revs=m.get("revs", 3), mode=m.get("mode", "median"),
                                 settle=m.get("settle", 0.3), speed=m.get("speed", 600),
                                 roll=m.get("roll", 180), mount_h=m.get("mountH", 90), cw=m.get("cw", True))
                    hub.scanner = sc
                    sc.start()
                    hub.push_info(msg=f"自动扫描 {sc.a0}°→{sc.a1}° · 步进 {sc.step}° · 每站 {sc.revs} 圈 · {sc.mode}")
            elif cmd == "scan_stop":
                sc = hub.scanner
                if sc is not None and sc.is_alive():
                    sc.stop_evt.set()
                    hub.push_info(msg="正在停止扫描…")

    t1 = asyncio.create_task(sender())
    t2 = asyncio.create_task(receiver())
    try:
        done, _pending = await asyncio.wait({t1, t2}, return_when=asyncio.FIRST_COMPLETED)
        for t in done:
            if not t.cancelled() and t.exception() is not None:
                import traceback
                traceback.print_exception(type(t.exception()), t.exception(), t.exception().__traceback__)
    finally:
        for t in (t1, t2):
            t.cancel()
        with hub.lock:
            # 不能用 in/remove：deque 内容相等时 == 成立，会把别人的队列（如扫描器的）删掉
            hub.subs[:] = [x for x in hub.subs if x is not q]
            hub.msg_subs[:] = [x for x in hub.msg_subs if x is not mq]
            print(f"[ws] close: subs={len(hub.subs)} msg_subs={len(hub.msg_subs)}", flush=True)


def http_server(web_dir: Path, port: int):
    import http.server
    import functools
    import socketserver

    class Quiet(http.server.SimpleHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def end_headers(self):          # 禁止浏览器缓存旧 JS/HTML，改完页面刷新即生效
            self.send_header("Cache-Control", "no-store, max-age=0")
            super().end_headers()

    class Srv(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    handler = functools.partial(Quiet, directory=str(web_dir))
    httpd = Srv(("127.0.0.1", port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


async def main_async(args):
    hub = Hub()
    reader = None
    if args.port and args.port.lower() != "none":
        if args.port.lower() == "fake":
            reader = FakeReader(hub)
            reader.start()
            reader = type("R", (), {"ser": None, "stop_evt": reader.stop_evt})()  # 只保留可写检查
        elif args.port.lower().startswith("tcp://"):
            # WiFi 桥：--port tcp://192.168.1.101:8889
            rest = args.port[6:]
            host, _, p = rest.partition(":")
            reader = NetReader(hub, host, int(p) if p else 8889, send_start=not args.no_start)
            reader.start()
        else:
            reader = Reader(hub, args.port, args.baud, send_start=not args.no_start, auto_baud=args.baud == 0)
            reader.start()

    http_server(WEB_DIR, args.http)

    port = None
    for _ in range(20):
        try:
            port = args.ws
            server = await ws_serve(
                lambda ws: ws_handler(ws, hub, reader),
                "127.0.0.1", port, ping_interval=None,
            )
            break
        except OSError:
            await asyncio.sleep(0.25)
    if port is None:
        raise SystemExit("WebSocket 端口被占用")

    print(f"[bridge] HTTP  http://127.0.0.1:{args.http}/")
    print(f"[bridge] WS    ws://127.0.0.1:{args.ws}")
    if reader:
        print(f"[bridge] SERIAL {args.port} @ {'auto' if args.baud == 0 else args.baud}")
    else:
        print("[bridge] SERIAL 未指定 (仅模拟/Web Serial)")
    async with server:
        await server.serve_forever()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM7")
    ap.add_argument("--baud", type=int, default=230400, help="0 = 自动探测")
    ap.add_argument("--no-start", action="store_true", help="不发送启动命令")
    ap.add_argument("--http", type=int, default=8777)
    ap.add_argument("--ws", type=int, default=8778)
    args = ap.parse_args()
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
