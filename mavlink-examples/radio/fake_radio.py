#!/usr/bin/env python3
"""假電台：沒有 SiK 硬體時，每秒送一則 RADIO_STATUS 給監看器，訊號在 60 秒內由強變弱再變強。

用法：python3 fake_radio.py [目標位址 預設 127.0.0.1:14540]
"""
import random
import sys
import time

from pymavlink import mavutil

target = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1:14540"
# 用 SiK 的身分（系統 51、元件 68）送出
conn = mavutil.mavlink_connection("udpout:" + target, source_system=51, source_component=68)

NOISE = 40                       # 背景雜訊的原始值，約 -106 dBm
start = time.monotonic()
rxerrors = fixed = 0
while True:
    t = time.monotonic() - start
    phase = (t % 60) / 60
    margin = 30 - 30 * (phase * 2 if phase < 0.5 else (1 - phase) * 2)   # 30 dB → 0 → 30 dB
    rssi = int(NOISE + margin * 1.9)
    remrssi = max(NOISE, rssi - 4 + random.randint(-2, 2))              # 另一端稍微差一點
    if margin < 10:
        rxerrors += random.randint(0, int(10 - margin))
        fixed += random.randint(0, 2)
    txbuf = 100 if margin > 8 else int(30 + margin * 8)                 # 鏈路差時緩衝區被塞住
    conn.mav.radio_status_send(rssi, remrssi, txbuf, NOISE, NOISE + 2,
                               rxerrors & 0xFFFF, fixed & 0xFFFF)
    print(f"{t:5.0f}s 餘量 {margin:4.1f} dB  rssi {rssi}  txbuf {txbuf}%")
    time.sleep(1)
