#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""编码器线性度：按 30° 步进走 ±180°，比对「指令角」与「编码器角」的偏差（看磁铁偏心影响）"""
import time

import tmp_enc_probe as P
import scan_low as S

c = P.Conn()
c.send(S.START_CMD)
time.sleep(1.0)
c.poll(1.2)
print("enc:", c.last, " status=0x%02X" % c.last[1])
c.send(S.stepper_frame(S.OP_EN, 1))
time.sleep(0.3)
c.send(S.stepper_frame(S.OP_ZERO))
time.sleep(0.3)
c.poll(0.4)
e0 = c.last[0]
print("零点 raw=%d" % e0)

print("%8s %8s %8s %10s %10s" % ("指令角", "raw", "编码器角", "Δcounts", "偏差°"))
for tgt in (-180, -150, -120, -90, -60, -30, 0, 30, 60, 90, 120, 150, 180):
    steps = int(round(tgt * 3200 / 360))
    c.send(S.stepper_frame(S.OP_ABS, steps, 400))
    if not c.wait_done():
        print("  %+7d 超时" % tgt)
        continue
    c.poll(0.25)
    raw = c.last[0]
    d = ((raw - e0 + 2048) % 4096) - 2048
    deg = d * 360.0 / 4096.0
    print("%+8d %8d %+8.2f %+10d %+10.2f" % (tgt, raw, deg, d, deg - tgt))

c.send(S.stepper_frame(S.OP_ABS, 0, 400))
c.wait_done()
c.send(S.stepper_frame(S.OP_EN, 0))
print("完成")
