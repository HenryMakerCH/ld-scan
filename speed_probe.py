import sys, time
sys.path.insert(0, "D:/hermes/ld-lidar")
from bridge import crc8, START_CMD, STOP_CMD
import serial

def speed_cmd(dps):
    b = bytearray([0x54, 0xA2, 0x04]) + int(dps).to_bytes(2, "little") + b"\x00\x00"
    b.append(crc8(bytes(b)))
    return bytes(b)

s = serial.Serial("COM7", 230400, timeout=0.02)
s.setDTR(False); s.setRTS(False)
s.write(START_CMD); s.flush(); time.sleep(0.5)


def measure(tag, secs=2.0):
    s.reset_input_buffer()
    t0 = time.time(); raw = b""
    while time.time() - t0 < secs:
        raw += s.read(8192)
    i = n = 0; speeds = []; angles = set()
    while i + 47 <= len(raw):
        if raw[i] == 0x54 and raw[i + 1] == 0x2C and crc8(raw[i:i + 46]) == raw[i + 46]:
            n += 1
            speeds.append(raw[i + 2] | (raw[i + 3] << 8))
            st = (raw[i + 4] | (raw[i + 5] << 8)) / 100.0
            angles.add(round(st, 1))
            i += 47
        else:
            i += 1
    sp = sum(speeds) / len(speeds) if speeds else 0
    rev_per_s = sp / 360.0
    print(f"{tag:14s} frames/s={n/secs:6.1f}  speed={sp:7.1f} deg/s ({sp/6:5.1f} rpm)  "
          f"pts/s={n*12/secs:6.0f}  每圈约 {n*12/secs/max(rev_per_s,1e-6):6.0f} 点 → {360/max(n*12/secs/max(rev_per_s,1e-6),1):.2f}°/点")


measure("原始(默认)")

for hz, dps in ((6.0, 2160), (4.0, 1440), (2.0, 720), (8.0, 2880)):
    c = speed_cmd(dps)
    s.write(c); s.flush()
    time.sleep(0.8)
    measure(f"设 {hz}Hz {dps}dps")

# 恢复默认
s.write(speed_cmd(2518)); s.flush(); time.sleep(0.8)
measure("恢复 2518dps")
s.close()
