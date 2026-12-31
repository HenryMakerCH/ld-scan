#!/usr/bin/env python3
"""离线自检: 合成 LD 帧 -> Hub.feed -> 校验解析数量 / CRC / 角度。"""
import struct, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bridge import Hub, crc8


def make_frame(speed_dps, start_deg, end_deg, dists, confs, ts=0):
    b = bytearray(47)
    b[0] = 0x54; b[1] = 0x2C
    b[2:4] = struct.pack("<H", speed_dps)
    b[4:6] = struct.pack("<H", int(start_deg * 100))
    for k in range(12):
        b[6 + k * 3: 6 + k * 3 + 3] = struct.pack("<HB", dists[k], confs[k])
    b[42:44] = struct.pack("<H", int(end_deg * 100))
    b[44:46] = struct.pack("<H", ts)
    b[46] = crc8(bytes(b[:46]))
    return bytes(b)


hub = Hub()
n_frames = 20
stream = b""
for f in range(n_frames):
    start = (f * 12 * 0.8) % 360
    end = (start + 11 * 0.8) % 360
    dists = [100 + i * 7 for i in range(12)]
    confs = [200] * 12
    stream += make_frame(2518, start, end, dists, confs, ts=f)

# 故意按 37 字节一片喂, 测跨 chunk 对齐
chunks = [stream[i:i + 37] for i in range(0, len(stream), 37)]
# 前面塞垃圾字节 + 一条 CRC 损坏帧
garbage = b"\x11\x22\x54\x2c" + bytes([0x54, 0x2c]) + b"\x00" * 45
hub.feed(garbage)
for c in chunks:
    hub.feed(c)

snap = hub.snapshot()
print("frames:", hub.frames, "crc_err:", hub.crc_err, "pts:", len(snap["pts"]),
      "speed:", hub.speed)
assert hub.frames == n_frames, hub.frames
assert len(snap["pts"]) == n_frames * 12, len(snap["pts"])
assert snap["pts"][0][1] == 100 and snap["pts"][0][2] == 200
assert abs(snap["pts"][0][0] / 100 - 0.0) < 1e-6
assert snap["pts"][12][0] / 100 == round((12 * 0.8) % 360, 2), snap["pts"][12]
print("OK  sample pt0:", snap["pts"][0], " pt12:", snap["pts"][12])
