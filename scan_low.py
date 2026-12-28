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
  * yaw 映射：按「样本序号」线性（不是到达时间戳）—— Wi-Fi 卡顿后的积压数据成串到达，
    用时间戳会把样本压成一坨（缺口+尖峰）；序号映射对到达抖动免疫（云台匀速、雷达帧率稳）。
  * 进度：每 1 s 在 stdout 打一行（pass / 当前 yaw / 百分比 / 样本数 / 剩余秒），同时写 out/progress.json
    （字段 pass_, passes, role, yaw, pct, samples, elapsed, eta, finished）→ 外部/Agent 读它就知道进度。

输出目录 scans/run_<时间戳>/ : raw.npz（yaw/a100/d/c/pass）, meta.json, live_*.png, fine.ply

用法:
  python scan_low.py                                  # 默认策略：±91°（外扩 1°）2 趟 = 粗扫 40 + 精扫 10 步/s，约 205 s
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


def load_enc_calib(path=None):
    """读 enc_calib.json（5° 步进测的「指令角 − 编码器角」表）→ (x_enc_deg, corr_deg, 表零点 raw)"""
    p = Path(path) if path else Path(__file__).with_name("enc_calib.json")
    if not p.exists():
        return None
    j = json.loads(p.read_text(encoding="utf-8"))
    xs = np.array([r["enc"] for r in j["rows"]], dtype=np.float64)
    cs = np.array([-r["err"] for r in j["rows"]], dtype=np.float64)
    o = np.argsort(xs)
    return xs[o], cs[o], float(j.get("enc0", 0))


ENC_CAL = load_enc_calib()


def load_enc_zero(path=None):
    """enc_zero.json：set_zero.py 定义的绝对零度基准（AS5600 raw）"""
    p = Path(path) if path else Path(__file__).with_name("enc_zero.json")
    if not p.exists():
        return None
    try:
        return int(json.loads(p.read_text(encoding="utf-8"))["raw_zero"])
    except Exception:
        return None


ENC_ZERO = load_enc_zero()


def enc_correction(yaw_rel, enc0, cal):
    """yaw_rel 是相对 enc0 的编码器角；表里的 x 是相对表零点 raw 的编码器角 → 加回修正量"""
    if cal is None or enc0 is None:
        return yaw_rel
    xs, cs, z0 = cal
    delta = ((enc0 - z0 + 2048.0) % 4096.0 - 2048.0) * (360.0 / 4096.0)
    x = (yaw_rel + delta + 180.0) % 360.0 - 180.0
    return yaw_rel + np.interp(x, xs, cs)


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
        self.enc = None          # 最新 #ENC raw（None = 还没收到编码器读数）
        self.enc_st = 0
        self.enc_ok = 0
        self.enc_n = 0

    # -- 解析 --
    def _feed(self, data: bytes, t: float, enc: float = -1.0):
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
                pts.append((t, a100, d, c, enc))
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
        # 按流内顺序处理：#STEP / #ENC 文本行与其前后的雷达字节；#ENC 决定其后样本的编码器值
        while buf:
            i1, i2 = buf.find(b"#STEP"), buf.find(b"#ENC")
            cands = [x for x in (i1, i2) if x >= 0]
            if not cands:
                # 末尾可能是半个文本行（"#EN" / "#ST" …），留着等下一个 chunk
                tail = 0
                for pre in (b"#STEP", b"#ENC"):
                    for L in range(1, len(pre)):
                        if buf.endswith(pre[:L]):
                            tail = max(tail, len(buf) - L)
                enc_f = -1.0 if self.enc is None else float(self.enc)
                if tail > 0:
                    self._feed(bytes(buf[:tail]), t, enc_f)
                    del buf[:tail]
                else:
                    self._feed(bytes(buf), t, enc_f)
                    buf.clear()
                break
            i = min(cands)
            if i > 0:
                seg = bytes(buf[:i])
                del buf[:i]
                self._feed(seg, t, -1.0 if self.enc is None else float(self.enc))
                continue
            j = buf.find(b"\n")
            if j < 0:
                break                       # 半截文本行，等下一个 chunk
            line = bytes(buf[:j]).decode("ascii", "replace").strip()
            del buf[:j + 1]
            if line.startswith("#ENC"):
                f = line.split()
                try:
                    self.enc = int(f[1]); self.enc_st = int(f[2]); self.enc_ok = int(f[3])
                    self.enc_n += 1
                    if self.enc_ok != 1:        # 编码器没通（I2C 无应答）→ 读数不可信，标记无效
                        self.enc = -1
                except Exception:
                    pass
            else:
                with self.lock:
                    self.notes.append((t, line))
        self._tbuf = buf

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
        self.fix_gaps = bool(getattr(args, "fix_gaps", 0))   # 扫完自动补扫弱列区间
        self.fix_speed = int(getattr(args, "fix_speed", 10)) # 补扫用的平台速度（步/s）
        self._ni = 0
        self._buf = []           # [(yaw ndarray, a100 ndarray, d ndarray, c ndarray, pass int)]
        self.enc0 = None         # OP_ZERO 时的编码器 raw（yaw 零点）
        self.enc_sign = 1.0      # 编码器方向（+1/-1，起始位就位后自检）
        self._yaw_src = "index"  # 最近一趟的 yaw 来源: "enc" | "index"
        self._lock = threading.Lock()
        self.out_dir = None      # main() 里设为输出目录（进度写 progress.json 用）
        self.cur = None          # 进行中趟：dict(t0, yaw_from, yaw_to, dur) → 进度 yaw 估算
        self._viz_i = 0          # viz_stream 已消费到 link.samples 的位置

    # -- 日志/文本 --
    def wait_note(self, word, timeout=30.0, prog=None):
        """等固件 #STEP 文本；prog 非空时每 1 s 打印一行进度并写 run/progress.json（供外部读进度）"""
        t0 = time.perf_counter()
        last = 0.0
        while time.perf_counter() - t0 < timeout:
            with self.link.lock:
                new = self.link.notes[self._ni:]
                self._ni = len(self.link.notes)
            for t, ln in new:
                if word in ln:
                    return t, ln
            now = time.perf_counter()
            if prog and now - last >= 1.0:
                last = now
                el = now - prog["t0"]
                frac = min(1.0, max(0.0, el / prog["dur"]))
                yaw = prog["yaw_from"] + (prog["yaw_to"] - prog["yaw_from"]) * frac
                with self.link.lock:
                    n = len(self.link.samples) - prog["k0"]
                rec = dict(pass_=prog["k"], passes=self.passes, role=prog["role"],
                           yaw=round(yaw, 2), pct=round(100 * frac, 1), samples=int(n),
                           elapsed=round(el, 1), eta=round(max(0.0, prog["dur"] - el), 1),
                           finished=False)
                print(f"[scan] pass {prog['k']}/{self.passes} [{prog['role']}] yaw {yaw:+6.1f}°  "
                      f"{100 * frac:3.0f}%  样本 {n:7d}  剩余 {max(0.0, prog['dur'] - el):5.0f} s", flush=True)
                try:
                    (Path(self.out_dir) / "progress.json").write_text(
                        json.dumps(rec, ensure_ascii=False), encoding="utf-8")
                except Exception:
                    pass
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
        role = "粗扫" if eff_speed(speed) >= 30 else "精扫"
        prog = dict(t0=self.cur["t0"], dur=self.cur["dur"], yaw_from=self.cur["yaw_from"],
                    yaw_to=self.cur["yaw_to"], k=len(self._buf) + 1, role=role, k0=k0)
        t_done, note = self.wait_note("done", max(30.0, expected * 1.5 + 10), prog=prog)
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
        # TCP 卡顿后的尾包会晚到：等 0.25 s 把这一趟的样本收齐（下一趟还没发指令）
        time.sleep(0.25)
        with self.link.lock:
            raw = self.link.samples[k0:]
        if not raw:
            z = np.zeros(0, dtype=np.float64)
            return z, z.astype(np.int64), z, z.astype(np.int64), 0, ms
        arr = np.asarray(raw, dtype=np.float64)
        n = len(arr)
        a100 = arr[:, 1].astype(np.int64)
        d = arr[:, 2].astype(np.int64)
        c = arr[:, 3].astype(np.int64)
        enc = arr[:, 4] if arr.shape[1] > 4 else np.full(n, -1.0)
        # yaw 来源优先级：
        #   1) AS5600 磁编码器绝对角（sample 带 enc；#ENC 每 5 ms 一行，按流内顺序跟随样本）
        #      → 不再依赖时间，也不依赖云台匀速
        #   2) 退路：趟内样本序号线性（时间戳会被 TCP 卡顿压扁，见 RESEARCH §20.2）
        if self.enc0 is not None and n and (enc >= 0).mean() > 0.8:
            yaw = (((enc - self.enc0 + 2048.0) % 4096.0 - 2048.0) * (360.0 / 4096.0)) * self.enc_sign
            # enc 只有 0.0879°/count 的量化台阶（10 步/s 下一档要 78 ms ≈ 75 个样本）→ 去量化：
            # 每个台阶内按样本序号线性过渡到下一档读数（云台匀速 → 台阶内真实角是线性爬坡）
            chg = np.flatnonzero(np.diff(yaw) != 0.0) + 1
            starts = np.r_[0, chg]
            ends = np.r_[chg, n]
            for j in range(len(starts) - 1):
                s0, s1 = int(starts[j]), int(ends[j])
                v0 = yaw[s0]
                v1 = yaw[int(starts[j + 1])]
                yaw[s0:s1] = v0 + (v1 - v0) * (np.arange(s1 - s0) + 0.5) / (s1 - s0)
            # 磁铁偏心造成的 S 形非线性（±0.76°）→ 用 5° 校准表（enc_calib.json）扣掉
            yaw = enc_correction(yaw, self.enc0, ENC_CAL)
            self._yaw_src = "enc"
        else:
            yaw = yaw_from + (yaw_to - yaw_from) * (np.arange(n, dtype=np.float64) + 0.5) / n
            self._yaw_src = "index"
        return yaw, a100, d, c, len(arr), ms

    def _fix_gaps(self, thresh=0.6):
        """扫完看 0.25° 列样本数；被 Wi-Fi 塌陷挖掉的弱列区间再慢速补扫（默认 10 步/s）。
        只补一次（补完不再递归检查）。"""
        with self._lock:
            if not self._buf:
                return
            yaw_all = np.concatenate([b[0] for b in self._buf])
        m = np.abs(yaw_all) <= 90.0
        iy = np.floor((yaw_all[m] + 90.0) / 0.25).astype(int)
        ok = (iy >= 0) & (iy < 720)
        cnt = np.bincount(iy[ok], minlength=720)
        med = float(np.median(cnt)) if cnt.size else 0.0
        if med <= 0:
            return
        weak = np.where(cnt < thresh * med)[0]
        if weak.size == 0:
            print("[scan] 补扫检查: 无弱列 ✓", flush=True)
            return
        blocks = []
        s0 = p0 = int(weak[0])
        for w in weak[1:]:
            w = int(w)
            if w <= p0 + 2:
                p0 = w
            else:
                blocks.append((s0, p0))
                s0 = p0 = w
        blocks.append((s0, p0))
        print("[scan] 补扫检查: 弱列 %d 个 → %d 个区间 %s (中位 %.0f)" % (
            weak.size, len(blocks),
            [(round(-90 + a * 0.25, 1), round(-90 + b * 0.25, 1)) for a, b in blocks], med), flush=True)
        for bi, (a, b) in enumerate(blocks):
            ylo = max(-91.5, -90.0 + a * 0.25 - 0.5)
            yhi = min(91.5, -90.0 + b * 0.25 + 0.5)
            self.move_abs(ylo, max(self.speed, 1000))   # 快速转到区间起点（不计入本趟）
            k = len(self._buf)
            yaw2, a100, d, c, n, ms = self.sweep(ylo, yhi, self.fix_speed)
            with self._lock:
                self._buf.append((yaw2, a100, d, c, np.full(len(yaw2), k, dtype=np.int64)))
            self.pass_info.append(dict(pass_=k + 1, yaw_from=ylo, yaw_to=yhi, rpm=None,
                                       speed=self.fix_speed, n=n, ms=ms,
                                       yaw_map=self._yaw_src, enc0=self.enc0, enc_sign=self.enc_sign,
                                       fix_gap=True))
            print("[scan] 补扫 %d/%d: %+.2f° → %+.2f°  %d 样本  %d ms" % (
                bi + 1, len(blocks), ylo, yhi, n, ms), flush=True)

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
        time.sleep(0.25)
        self.enc0 = link.enc if (link.enc is not None and link.enc >= 0) else None   # 编码器零点（None = 未接/未通）
        if self.enc0 is not None:
            print(f"[scan] 编码器: 零点 raw={self.enc0} status=0x{link.enc_st:02X} ok={link.enc_ok} "
                  f"({link.enc_n} 行 #ENC)", flush=True)
        else:
            print("[scan] ⚠ 没收到 #ENC（编码器未接/固件未更新）→ 退回序号映射", flush=True)
        # 绝对零度基准（enc_zero.json）：先把云台转到基准位，再把那里定义为 0°
        if ENC_ZERO is not None and self.enc0 is not None:
            yaw_now = ((self.enc0 - ENC_ZERO + 2048) % 4096 - 2048) * 360.0 / 4096.0
            if abs(yaw_now) > 0.15:
                print(f"[scan] 绝对基准 raw={ENC_ZERO}：当前 {yaw_now:+.2f}° → 先转到基准位", flush=True)
                self.move_abs(-yaw_now, max(self.speed, 1000))
                link.send(stepper_frame(OP_ZERO))
                time.sleep(0.25)
            self.enc0 = float(ENC_ZERO)
            print(f"[scan] 使用绝对零度基准 enc_zero.json raw={ENC_ZERO}", flush=True)
        # 先快速转到起始角（不采数据）
        t0 = time.perf_counter()
        self.move_abs(start, max(self.speed, 1000))
        print(f"[scan] 起始位就位 ({start}°)", flush=True)
        if self.enc0 is not None and link.enc is not None and abs(start) > 5:
            a = ((link.enc - self.enc0 + 2048) % 4096 - 2048) * 360.0 / 4096.0
            self.enc_sign = 1.0 if a * start > 0 else -1.0
            print(f"[scan] 编码器: 起点 raw={link.enc} → {a:+.2f}°（期望 {start:+.0f}°）方向 {self.enc_sign:+.0f}",
                  flush=True)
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
            self.pass_info.append(dict(pass_=k + 1, yaw_from=cur, yaw_to=tgt, rpm=rpm, speed=spd, n=n, ms=ms,
                                       yaw_map=self._yaw_src, enc0=self.enc0, enc_sign=self.enc_sign))
            role = "粗扫" if eff_speed(spd) >= 30 else "精扫"
            print(f"[scan] pass {k+1}/{self.passes} [{role}]: {cur:+.0f}° → {tgt:+.0f}°  {n} 样本  {ms} ms  {rate:.0f} pts/s  rpm={rpm}  plat_speed={eff_speed(spd)}", flush=True)
            cur = tgt
        # ---- 可选：自动补扫（--fix-gaps 1）----
        if self.fix_gaps:
            try:
                self._fix_gaps()
            except Exception as e:
                print(f"[scan] 补扫出错: {e}", flush=True)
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
    ap.add_argument("--start", type=float, default=-92.0, help="外扩 2°：端点落在外侧，后处理裁 ±90（编码器校准后实际约 −92.6…+91.7）")
    ap.add_argument("--end", type=float, default=92.0)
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
    ap.add_argument("--fix-gaps", type=int, default=0, help="1 = 扫完自动补扫弱列区间（Wi-Fi 塌陷留下的小洞）")
    ap.add_argument("--fix-speed", type=int, default=10, help="补扫速度（步/s，默认 10）")
    args = ap.parse_args()

    out = Path(args.out) if args.out else HERE / "scans" / time.strftime("run_%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    link = Link(args.host, args.port)
    link.start()
    sc = Sweeper(link, args)
    sc.out_dir = out                      # 进度写 out/progress.json（每 1 s，另在 stdout 打一行）
    t0 = time.perf_counter()
    try:
        sc.run(args.start, args.end)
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
    try:
        (out / "progress.json").write_text(
            json.dumps(dict(finished=True, samples=int(len(d))), ensure_ascii=False), encoding="utf-8")
    except Exception:
        pass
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
