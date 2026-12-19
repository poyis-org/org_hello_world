#!/usr/bin/env python3
"""數傳鏈路監看器：每秒印出電台回報的訊號、雜訊、緩衝區，以及從 MAVLink 序號算出的丟包率。

用法：
  python3 radio_monitor.py /dev/ttyUSB0 57600        # 地面端 SiK 電台（Windows 用 COM5 之類）
  python3 radio_monitor.py udpin:0.0.0.0:14540       # SITL，搭配 fake_radio.py
"""
import sys
import time

from pymavlink import mavutil

M = mavutil.mavlink
SIK = (51, 68)            # SiK 電台送 RADIO_STATUS 用的系統／元件編號（'3'、'D'）


def dbm(raw):
    """SiK RSSI 原始值 → dBm（近似）。"""
    return raw / 1.9 - 127


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else "udpin:0.0.0.0:14540"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 57600
    conn = mavutil.mavlink_connection(url, baud=baud, source_system=255, source_component=190)

    last_seq = {}             # (sysid, compid) -> 上一個序號
    got = lost = 0
    radio = None              # 最新一則 RADIO_STATUS
    prev_err = None           # 上一秒的 (rxerrors, fixed)
    next_print = time.monotonic() + 1
    next_hb = 0.0

    print("時間   本地dBm 遠端dBm 本地餘量 遠端餘量 txbuf 錯誤/s 修正/s 丟包")
    while True:
        now = time.monotonic()
        if now >= next_hb:        # 送地面站心跳：SiK 要看到心跳才會開始插入 RADIO_STATUS
            next_hb = now + 1
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)

        msg = conn.recv_match(blocking=True, timeout=0.2)
        if msg is not None and msg.get_type() != "BAD_DATA":
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if msg.get_type() == "RADIO_STATUS":
                if src == SIK:
                    radio = msg
            else:
                seq = msg.get_seq()
                if src in last_seq:
                    gap = (seq - last_seq[src] - 1) & 0xFF
                    if gap < 200:              # 大跳躍多半是重複或亂序，不算
                        lost += gap
                        last_seq[src] = seq
                else:
                    last_seq[src] = seq
                got += 1

        if time.monotonic() >= next_print:
            next_print += 1
            loss = f"{100 * lost / (got + lost):4.1f}%" if got + lost else "  -  "
            got = lost = 0
            if radio is None:
                print(f"{time.strftime('%H:%M:%S')}  （還沒收到 RADIO_STATUS）                     {loss}")
                continue
            r = radio
            err = (r.rxerrors, r.fixed)
            d_err = d_fix = 0
            if prev_err is not None:
                d_err = (err[0] - prev_err[0]) & 0xFFFF
                d_fix = (err[1] - prev_err[1]) & 0xFFFF
            prev_err = err
            print(f"{time.strftime('%H:%M:%S')} {dbm(r.rssi):7.1f} {dbm(r.remrssi):7.1f}"
                  f" {(r.rssi - r.noise) / 1.9:7.1f}dB {(r.remrssi - r.remnoise) / 1.9:7.1f}dB"
                  f" {r.txbuf:4d}% {d_err:6d} {d_fix:6d}  {loss}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
