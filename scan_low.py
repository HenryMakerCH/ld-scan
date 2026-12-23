#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
底层扫描（不走网页 / 不用 WS）：直连 ESP32-C3 Wi-Fi 桥（TCP 8889）。

思路（相对旧「逐站停车」方案）：
  * 云台（第二轴）**连续匀速旋转**，不再每站停一下；
    雷达点到达时间戳（本地 TCP 分块 ~3 ms）线性换算成平台方位角 yaw，
    所以每个点都有自己的 yaw（等效「无级」站位）。
  * 一次命令转 180°（speed=100 步/s ≈ 11.25°/s → 16 s），往返多趟（--passes）
    累积原始样本，样本按 (yaw, 仰角) 网格取中位数 → 精细点云（refine.py 也可重跑）。
  * 扫描过程中后台线程用 matplotlib 画累积点云，每 --snap-every 秒存一张 PNG（--live 则弹窗口）。

输出目录 scans/run_<时间戳>/ : raw.npz（yaw/a100/d/c/pass）, meta.json, live_*.png, fine.ply

用法:
  python scan_low.py                                  # 默认策略：±91°（外扩 1°）2 趟 = 粗扫 40 + 精扫 10 步/s，约 205 s，带实时窗口
  python scan_low.py --start -30 --end 30 --passes 1 --speed-list 10   # 小范围快速自测
  扫完自动跑 post_scan.postprocess：裁 ±90 → 覆盖率/端部/两趟报告 → 8 mm 体素 fine_voxel.ply + shots/
  速度会被固件量化到 5 步/s 的整数倍（见 eff_speed）。
"""
import argparse
import json
import math
import socket
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
STEPS_PER_REV = 3200
FRAME_LEN = 47
START_CMD = bytes([0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E])
STOP_CMD = bytes([0x54, 0xA1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x4A])
OP_REL, OP_ABS, OP_EN, OP_ZERO, OP_STATUS = 0x10, 0x11, 0x12, 0x13, 0x14


def make_speed_cmd(dps: int) -> bytes:
    """A2 设雷达转速: 54 A2 04 <deg/s LE 2B> 00 00 <crc8>"""
    dps = max(120, min(4000, int(dps)))
    b = bytearray([0x54, 0xA2, 0x04]) + dps.to_bytes(2, "little") + b"\x00\x00"
    b.append(crc8(bytes(b)))
    return bytes(b)


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if (c & 0x80) else ((c << 1) & 0xFF)
    return c


def eff_speed(speed: int) -> int:
    """固件把速度量化到 5 步/s 的整数倍：byte = round(speed/5)，实际 = byte*5（最小 5）"""
    return 0 if speed <= 0 else max(1, min(255, round(speed / 5))) * 5


def stepper_frame(op: int, value: int = 0, speed: int = 0) -> bytes:
    b = bytearray([0xF0, op]) + int(value).to_bytes(4, "little", signed=True)
    b.append(0 if speed <= 0 else max(1, min(255, round(speed / 5))))   # 固件 3：speed 字节 ×5 步/s
    b.append(crc8(bytes(b)))
    return bytes(b)


# ---------------------------------------------------------------- 网络读取
class Link(threading.Thread):
    """TCP 读线程：解析 47 B 雷达帧 → samples[(t, a100, d, c)]；#STEP 文本行 → notes[(t, line)]"""

    def __init__(self, host: str, port: int):
        super().__init__(daemon=True)
        self.host, self.port = host, port
        self.sock: socket.socket | None = None
        self.lock = threading.Lock()
        self.samples: list[tuple] = []
        self.notes: list[tuple] = []
        self.frames = 0
        self.crc_err = 0
        self.stop_evt = threading.Event()
        self.ready = threading.Event()
        self._buf = bytearray()
        self._tbuf = bytearray()

    # -- 解析 --
    def _feed(self, data: bytes, t: float):
        self._buf += data
        raw = self._buf
        i, n = 0, len(raw)
        pts = []
        while i + FRAME_LEN <= n:
            if raw[i] != 0x54 or raw[i + 1] != 0x2C:
                i += 1
                continue
            if crc8(raw[i:i + FRAME_LEN - 1]) != raw[i + FRAME_LEN - 1]:
                self.crc_err += 1
                i += 1
                continue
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
                a100 = int(round(((start + step * k) % 360.0) * 100))
                pts.append((t, a100, d, c))
            self.frames += 1
            i += FRAME_LEN
        del raw[:i]
        if len(raw) > FRAME_LEN * 64:
            del raw[:]
        if pts:
            with self.lock:
                self.samples.extend(pts)

    def _on_chunk(self, chunk: bytes):
        t = time.perf_counter()
        buf = self._tbuf
        buf += chunk
        # 剥出 #STEP 文本行
        while True:
            i = buf.find(b"#STEP")
            if i < 0:
                break
            j = buf.find(b"\n", i)
            if j < 0:
                break
            line = bytes(buf[i:j]).decode("ascii", "replace").strip()
            del buf[i:j + 1]
            with self.lock:
                self.notes.append((t, line))
        tail = buf.rfind(b"#STEP")
        if tail >= 0:                       # 半截文本行先留着
            data = bytes(buf[:tail])
            buf = bytearray(buf[tail:])
            self._tbuf = buf
        else:
            data = bytes(buf)
            buf.clear()
        if data:
            self._feed(data, t)

    def run(self):
        while not self.stop_evt.is_set():
            sock = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=3)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(0.5)
                self.sock = sock
                self.ready.set()
                while not self.stop_evt.is_set():
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    self._on_chunk(chunk)
            except Exception as e:
                print(f"[link] {e} · 1 s 后重连", flush=True)
            finally:
                self.ready.clear()
                self.sock = None
                try:
                    if sock:
                        sock.close()
                except Exception:
                    pass
            time.sleep(1.0)

    def send(self, data: bytes):
        s = self.sock
        if s is None:
            raise RuntimeError("未连接")
        s.sendall(data)


# ---------------------------------------------------------------- 数学工具
def to_xyz(yaw, elev_deg, dist, roll=180.0, mount_h=90.0, cw=True):
    """雷达局部仰角 + 平台方位角 → 世界坐标 (mm)。与旧 bridge 约定一致（yaw 取镜像负号）"""
    ang = np.radians(elev_deg * (1.0 if cw else -1.0) + roll)
    x0 = dist * np.cos(ang)
    z0 = mount_h + dist * np.sin(ang)
    yw = np.radians(-np.asarray(yaw, dtype=np.float64))
    return x0 * np.cos(yw), x0 * np.sin(yw), z0


def a100_to_elev(a100):
    return np.asarray(a100, dtype=np.float64) / 100.0


def bin_grid(yaw, a100, d, ybin=0.5, ebin=0.5, min_count=1):
    """(yaw, 仰角) 网格分箱取距离中位数。
    返回 elev_c(度), yaw_c(度), dmed, count (按 bin 排序的一维数组)"""
    yaw = np.asarray(yaw, dtype=np.float64)
    elev = a100_to_elev(a100)
    iy = np.floor(yaw / ybin).astype(np.int64)
    nb_e = int(round(360.0 / ebin))
    ie = np.floor((elev % 360.0) / ebin).astype(np.int64) % nb_e
    key = iy * nb_e + ie
    d = np.asarray(d, dtype=np.float64)
    o = np.lexsort((d, key))
    ks, ds = key[o], d[o]
    if len(ks) == 0:
        z = np.zeros(0)
        return z, z, z, np.zeros(0, dtype=np.int64)
    starts = np.r_[0, np.flatnonzero(ks[1:] != ks[:-1]) + 1]
    ends = np.r_[starts[1:], len(ks)]
    cnt = ends - starts
    lo = starts + (cnt - 1) // 2
    hi = starts + cnt // 2
    dmed = 0.5 * (ds[lo] + ds[hi])
    gk = ks[starts]
    giy, gie = gk // nb_e, gk % nb_e
    if min_count > 1:
        m = cnt >= min_count
        giy, gie, dmed, cnt = giy[m], gie[m], dmed[m], cnt[m]
    return (gie + 0.5) * ebin, (giy + 0.5) * ybin, dmed, cnt


# ---------------------------------------------------------------- 实时可视化（写流）
VIZ_DTYPE = np.dtype([("yaw", "<f4"), ("a100", "<i4"), ("d", "<u2")])


class VizFeed(threading.Thread):
    """每 every 秒把「上次以来」的新样本（进行中趟用线性 yaw 近似）追加到 run/viz_stream.bin。
    只做 numpy 轻活、不渲染 → 不抢采集线程的 GIL（渲染在独立进程 live_view.py 里）。
    另写 viz_status.json（累计样本数 / 趟进度）供查看器显示。"""

    def __init__(self, scanner, out_dir: Path, every=2.0):
        super().__init__(daemon=True)
        self.sc = scanner
        self.out = Path(out_dir)
        self.every = float(every)
        self.stop_evt = threading.Event()
        self.total = 0

    def run(self):
        f = open(self.out / "viz_stream.bin", "wb", buffering=0)
        try:
            while True:
                final = self.stop_evt.wait(self.every)
                got = self.sc.viz_new()
                if got is not None:
                    yaw, a100, d = got
                    rec = np.empty(len(yaw), dtype=VIZ_DTYPE)
                    rec["yaw"] = yaw
                    rec["a100"] = a100
                    rec["d"] = d
                    f.write(rec.tobytes())
                    self.total += len(yaw)
                    try:
                        (self.out / "viz_status.json").write_text(json.dumps(dict(
                            n=self.total, passes_done=self.sc.passes_done, passes=self.sc.passes,
                            t=round(time.time(), 1))), encoding="utf-8")
                    except Exception:
                        pass
                if final:
                    break
        finally:
            f.close()


# ---------------------------------------------------------------- 扫描控制
class Sweeper:
    def __init__(self, link: Link, args):
        self.link = link
        self.roll = float(args.roll)
        self.mount_h = float(args.mount_h)
        self.cw = not args.ccw
        self.ybin = float(args.ybin)
        self.ebin = float(args.ebin)
        self.speed = int(args.speed)
        self.passes = int(args.passes)
        self.passes_done = 0
        self.rpm_list = [int(x) for x in args.rpm_list.split(",") if x.strip()] if args.rpm_list else []
        self.speed_list = [int(x) for x in args.speed_list.split(",") if x.strip()] if args.speed_list else []
        self.pass_info = []
        self._ni = 0
        self._buf = []           # [(yaw ndarray, a100 ndarray, d ndarray, c ndarray, pass int)]
        self._lock = threading.Lock()
        self.cur = None          # 进行中趟：dict(t0, yaw_from, yaw_to, dur) → 预览用线性 yaw
        self._viz_i = 0          # viz_stream 已消费到 link.samples 的位置

    # -- 日志/文本 --
    def wait_note(self, word, timeout=30.0):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            with self.link.lock:
                new = self.link.notes[self._ni:]
                self._ni = len(self.link.notes)
            for t, ln in new:
                if word in ln:
                    return t, ln
            time.sleep(0.002)
        return None, ""

    def viz_new(self):
        """自上次调用以来到达的新样本 → (yaw_est, a100, d)；不在趟内的时间段丢弃"""
        with self.link.lock:
            new = self.link.samples[self._viz_i:]
            self._viz_i += len(new)
        cur = self.cur
        if not new or cur is None:
            return None
        arr = np.asarray(new, dtype=np.float64)
        dur = max(1e-6, cur["dur"])
        frac = (arr[:, 0] - cur["t0"]) / dur
        sel = (frac >= 0.0) & (frac <= 1.0)
        if not sel.any():
            return None
        a = arr[sel]
        yaw = cur["yaw_from"] + (cur["yaw_to"] - cur["yaw_from"]) * frac[sel]
        return yaw, a[:, 1].astype(np.int32), a[:, 2].astype(np.uint16)

    def snapshot(self):
        with self._lock:
            if not self._buf:
                z = np.zeros(0, dtype=np.float64)
                return z, z.astype(np.int64), z, z.astype(np.int64), z.astype(np.int64)
            yaw = np.concatenate([b[0] for b in self._buf])
            a100 = np.concatenate([b[1] for b in self._buf])
            d = np.concatenate([b[2] for b in self._buf])
            c = np.concatenate([b[3] for b in self._buf])
            p = np.concatenate([b[4] for b in self._buf])
            return yaw, a100, d, c, p

    # -- 发指令 --
    def move_abs(self, yaw_deg, speed, wait=True, timeout=30.0):
        steps = int(round(yaw_deg * STEPS_PER_REV / 360.0))
        self.link.send(stepper_frame(OP_ABS, steps, speed))
        if not wait:
            return None, ""
        return self.wait_note("done", timeout)

    # -- 一趟匀速扫场 --
    def sweep(self, yaw_from, yaw_to, speed):
        steps_from = int(round(yaw_from * STEPS_PER_REV / 360.0))
        steps_to = int(round(yaw_to * STEPS_PER_REV / 360.0))
        with self.link.lock:
            k0 = len(self.link.samples)
        self.cur = dict(t0=time.perf_counter(), yaw_from=float(yaw_from), yaw_to=float(yaw_to),
                        dur=abs(steps_to - steps_from) / max(1, eff_speed(speed)))
        self.link.send(stepper_frame(OP_ABS, steps_to, speed))
        expected = abs(steps_to - steps_from) / max(1, eff_speed(speed)) + 3.0
        t_done, note = self.wait_note("done", max(30.0, expected * 1.5 + 10))
        if t_done is None:
            raise RuntimeError("扫场超时（没收到 #STEP done）")
        ms = 0
        pos = steps_to
        # 解析 "#STEP done pos=%ld target=%ld ms=%lu"
        try:
            parts = dict(kv.split("=") for kv in note.split() if "=" in kv)
            ms = int(parts.get("ms", "0"))
            pos = int(parts.get("pos", str(steps_to)))
        except Exception:
            pass
        self.cur = None
        dur = max(1e-6, ms / 1000.0)
        t_start = t_done - dur
        with self.link.lock:
            raw = self.link.samples[k0:]
        if not raw:
            z = np.zeros(0, dtype=np.float64)
            return z, z.astype(np.int64), z, z.astype(np.int64), 0, ms
        arr = np.asarray(raw, dtype=np.float64)
        t = arr[:, 0]
        sel = (t >= t_start) & (t <= t_done)
        arr = arr[sel]
        if len(arr) == 0:
            z = np.zeros(0, dtype=np.float64)
            return z, z.astype(np.int64), z, z.astype(np.int64), 0, ms
        # 线性换算 yaw（t_start 平台在 yaw_from，t_done 在 yaw_to）
        yaw = yaw_from + (yaw_to - yaw_from) * (arr[:, 0] - t_start) / dur
        a100 = arr[:, 1].astype(np.int64)
        d = arr[:, 2].astype(np.int64)
        c = arr[:, 3].astype(np.int64)
        return yaw, a100, d, c, len(arr), ms

    def run(self, start, end, viz=None):
        link = self.link
        print(f"[scan] 等连接 {link.host}:{link.port} ...", flush=True)
        if not link.ready.wait(10.0):
            raise RuntimeError("连不上 ESP32 Wi-Fi 桥")
        # 雷达启动 + 确认有数据流（LD19 卡停态时第一个 54 A0 常常不转，要再发一次）
        for attempt in range(3):
            try:
                link.send(START_CMD)
                if not self.rpm_list:
                    link.send(make_speed_cmd(420 * 6))   # 回溯默认 420 rpm（上次扫描可能停在别的转速）
            except Exception:
                pass
            f0 = link.frames
            t_w = time.time()
            while time.time() - t_w < 1.5 and link.frames <= f0:
                time.sleep(0.05)
            if link.frames > f0:
                print(f"[scan] 雷达有数据流（第 {attempt+1} 次 START 生效）", flush=True)
                break
            print(f"[scan] 雷达无数据，重发 54 A0（{attempt+1}/3）", flush=True)
        else:
            print("[scan] ⚠ 雷达一直没数据：可能卡在停止态 → 拔雷达 5V 两秒重上电", flush=True)
        link.send(stepper_frame(OP_EN, 1))
        time.sleep(0.15)
        link.send(stepper_frame(OP_ZERO))           # 当前位置 = 0°
        time.sleep(0.15)
        # 先快速转到起始角（不采数据）
        t0 = time.perf_counter()
        self.move_abs(start, max(self.speed, 1000))
        print(f"[scan] 起始位就位 ({start}°)", flush=True)
        cur = start
        for k in range(self.passes):
            tgt = end if (k % 2 == 0) else start
            rpm = self.rpm_list[k % len(self.rpm_list)] if self.rpm_list else None
            spd = self.speed_list[k % len(self.speed_list)] if self.speed_list else self.speed
            if rpm is not None:
                link.send(make_speed_cmd(rpm * 6))          # 转速 度/分 → 度/秒
                time.sleep(0.9)                               # 等雷达转速稳定
            n0 = len(link.samples)
            yaw, a100, d, c, n, ms = self.sweep(cur, tgt, spd)
            with self._lock:
                self._buf.append((yaw, a100, d, c, np.full(len(yaw), k, dtype=np.int64)))
            self.passes_done = k + 1
            rate = n / max(1e-6, ms / 1000.0)
            self.pass_info.append(dict(pass_=k + 1, yaw_from=cur, yaw_to=tgt, rpm=rpm, speed=spd, n=n, ms=ms))
            role = "粗扫" if eff_speed(spd) >= 30 else "精扫"
            print(f"[scan] pass {k+1}/{self.passes} [{role}]: {cur:+.0f}° → {tgt:+.0f}°  {n} 样本  {ms} ms  {rate:.0f} pts/s  rpm={rpm}  plat_speed={eff_speed(spd)}", flush=True)
            cur = tgt
        # 回 0，关电机，停雷达
        self.move_abs(0.0, max(self.speed, 1000))
        link.send(stepper_frame(OP_EN, 0))
        try:
            link.send(STOP_CMD)                      # 54 A1：扫描结束停雷达（免得一直空转）
            print("[scan] 雷达已停 (54 A1)", flush=True)
        except Exception:
            pass
        print(f"[scan] 扫完，共 {time.perf_counter()-t0:.1f}s", flush=True)


def write_fine_ply(path: Path, yaw_c, elev_c, dmed, roll, mount_h, cw, max_range=3500.0):
    X, Y, Z = to_xyz(yaw_c, elev_c, dmed, roll, mount_h, cw)
    import matplotlib
    cmap = matplotlib.colormaps["turbo"]
    rgba = (cmap(np.clip(dmed / max_range, 0, 1)) * 255).astype(np.uint8)
    n = len(dmed)
    with open(path, "wb") as f:
        f.write(b"ply\nformat binary_little_endian 1.0\n")
        f.write(b"comment LD/STL lidar low-level sweep, units=mm, z=up, color=distance\n")
        f.write(f"element vertex {n}\n".encode())
        f.write(b"property float x\nproperty float y\nproperty float z\n")
        f.write(b"property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write(b"end_header\n")
        rec = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                 ("r", "u1"), ("g", "u1"), ("b", "u1")])
        rec["x"], rec["y"], rec["z"] = X, Y, Z
        rec["r"], rec["g"], rec["b"] = rgba[:, 0], rgba[:, 1], rgba[:, 2]
        f.write(rec.tobytes())
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.1.101")
    ap.add_argument("--port", type=int, default=8889)
    ap.add_argument("--start", type=float, default=-91.0, help="外扩 1°：端点落在外侧，后处理裁 ±90")
    ap.add_argument("--end", type=float, default=91.0)
    ap.add_argument("--passes", type=int, default=2, help="往返趟数（每趟 180°）")
    ap.add_argument("--speed", type=int, default=100, help="平台步/s（固件最小 100）")
    ap.add_argument("--rpm-list", default="", help="每趟雷达转速(转/分, 逗号分隔轮换)，如 420,300,180,120")
    ap.add_argument("--speed-list", default="40,10", help="每趟云台速度(步/s, 逗号分隔；固件量化到 5)：默认 40 粗扫 + 10 精扫")
    ap.add_argument("--roll", type=float, default=180.0)
    ap.add_argument("--mount-h", type=float, default=90.0)
    ap.add_argument("--ccw", action="store_true", help="雷达仰角方向反过来")
    ap.add_argument("--ybin", type=float, default=0.5, help="方位角分箱(°)")
    ap.add_argument("--ebin", type=float, default=0.5, help="仰角分箱(°)")
    ap.add_argument("--out", default="", help="输出目录（默认 scans/run_时间戳）")
    ap.add_argument("--snap-every", type=float, default=4.0, help="实时截图间隔 s（0=不截）")
    ap.add_argument("--live", action=argparse.BooleanOptionalAction, default=True,
                    help="弹本地预览窗口（live_view.py，默认开；--no-live 只存 PNG）")
    args = ap.parse_args()

    out = Path(args.out) if args.out else HERE / "scans" / time.strftime("run_%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    link = Link(args.host, args.port)
    link.start()
    sc = Sweeper(link, args)
    viz = None
    if args.snap_every > 0 or args.live:
        viz = VizFeed(sc, out, every=max(0.5, args.snap_every))
        viz.start()
        try:
            import subprocess
            import sys
            cmd = [sys.executable, str(HERE / "live_view.py"), str(out),
                   "--every", str(max(0.5, args.snap_every))]
            if not args.live:
                cmd.append("--headless")
            subprocess.Popen(cmd, close_fds=True)
            print("[scan] 实时预览%s已启动（live_view.py 独立进程）" % ("窗口" if args.live else "PNG 后台"), flush=True)
        except Exception as e:
            print(f"[scan] live_view 启动失败: {e}", flush=True)
    t0 = time.perf_counter()
    try:
        sc.run(args.start, args.end, viz)
    except KeyboardInterrupt:
        print("\n[scan] 中断", flush=True)
        for cmd in (stepper_frame(OP_EN, 0), STOP_CMD):
            try:
                link.send(cmd)
            except Exception:
                pass
    except Exception as e:
        print(f"[scan] 出错: {e}", flush=True)
        for cmd in (stepper_frame(OP_EN, 0), STOP_CMD):
            try:
                link.send(cmd)
            except Exception:
                pass
    if viz:
        viz.stop_evt.set()
        viz.join(timeout=20)
    # ---- 落盘 raw ----
    yaw, a100, d, c, p = sc.snapshot()
    np.savez_compressed(out / "raw.npz", yaw=yaw.astype(np.float32), a100=a100.astype(np.int32),
                        d=d.astype(np.uint16), c=c.astype(np.uint8), p=p.astype(np.uint8))
    meta = dict(args=dict(vars(args)), samples=int(len(d)), frames=link.frames, crc_err=link.crc_err,
                elapsed=round(time.perf_counter() - t0, 2), pass_info=sc.pass_info,
                finished=time.strftime("%Y-%m-%d %H:%M:%S"))
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    # ---- 精细点云 ----
    elev_c, yaw_c, dmed, cnt = bin_grid(yaw, a100, d, args.ybin, args.ebin)
    n = write_fine_ply(out / "fine.ply", yaw_c, elev_c, dmed, args.roll, args.mount_h, not args.ccw)
    print(f"[scan] raw {len(d)} 样本 → {n} bins → {out/'fine.ply'} ({out.stat().st_size if False else (out/'fine.ply').stat().st_size/1e6:.2f} MB)")
    print(f"[scan] 输出目录: {out}")
    # ---- 自动后处理：裁 ±90 → 覆盖率报告 → 8 mm 体素 + 画廊 ----
    if len(d):
        try:
            from post_scan import postprocess
            postprocess(out, trim_yaw=90.0, voxel=8.0)
        except Exception as e:
            print(f"[scan] 后处理失败（可手动 python post_scan.py {out}）: {e}")
    link.stop_evt.set()


if __name__ == "__main__":
    main()
