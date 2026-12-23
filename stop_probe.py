"""探测 LD 协议的「停止/启动电机」指令：发候选命令，看帧流是否停/恢复。"""
import sys, time, struct
sys.path.insert(0, "D:/hermes/ld-lidar")
from bridge import crc8
import serial

PORT = "COM7"
BAUD = 230400


def mk(payload8):
    return bytes(payload8) + bytes([crc8(bytes(payload8))])


CAND = {
    "start? ": mk([0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00]),
    "data=01": mk([0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x01]),
    "data=02": mk([0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x02]),
    "data=01le": mk([0x54, 0xA0, 0x04, 0x01, 0x00, 0x00, 0x00]),
    "len=02  ": mk([0x54, 0xA0, 0x02, 0x00, 0x00, 0x00, 0x00]),
    "a5 65   ": bytes([0xA5, 0x65]),
    "a5 60   ": bytes([0xA5, 0x60]),
}


def count_frames(s, secs):
    t0 = time.time()
    raw = b""
    while time.time() - t0 < secs:
        raw += s.read(8192)
    n = i = 0
    while i + 47 <= len(raw):
        if raw[i] == 0x54 and raw[i + 1] == 0x2C and crc8(raw[i:i + 46]) == raw[i + 46]:
            n += 1; i += 47
        else:
            i += 1
    return n, len(raw)


s = serial.Serial(PORT, BAUD, timeout=0.02)
s.setDTR(False); s.setRTS(False)
s.reset_input_buffer()

# 基线：发启动命令
s.write(CAND["start? "]); s.flush()
time.sleep(0.3)
s.reset_input_buffer()
n, ln = count_frames(s, 1.2)
print(f"baseline after start : frames={n} bytes={ln}")

for name, cmd in CAND.items():
    if name == "start? ":
        continue
    s.write(cmd); s.flush()
    time.sleep(0.35)
    s.reset_input_buffer()
    n2, ln2 = count_frames(s, 1.2)
    stopped = n2 < 5
    print(f"{name} {cmd.hex(' ')} -> frames={n2} bytes={ln2} {'*** STOPPED ***' if stopped else ''}")
    # 恢复
    s.write(CAND["start? "]); s.flush()
    time.sleep(0.4)
    s.reset_input_buffer()
    n3, _ = count_frames(s, 1.0)
    print(f"   resume after start -> frames={n3}")
    if n3 < 5:
        print("   !! 未能恢复，重发 start 3 次")
        for _ in range(3):
            s.write(CAND["start? "]); s.flush(); time.sleep(0.4)
s.close()
