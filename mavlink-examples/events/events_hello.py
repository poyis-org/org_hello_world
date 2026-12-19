#!/usr/bin/env python3
"""入門篇：把 PX4 送出的 EVENT 和 STATUSTEXT 並排印出來。

用法（SITL 開著時）：
  python3 events_hello.py                       # 預設 udpin:0.0.0.0:14540
  python3 events_hello.py udpin:0.0.0.0:14550   # QGC 沒開時也可以聽 14550
"""
import os
import sys
import time

os.environ['MAVLINK20'] = '1'      # EVENT 的編號是 410，只有 MAVLink 2 裝得下
from pymavlink import mavutil      # noqa: E402

M = mavutil.mavlink
LEVELS = ['Emergency', 'Alert', 'Critical', 'Error', 'Warning',
          'Notice', 'Info', 'Debug', 'Protocol', 'Disabled']


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else 'udpin:0.0.0.0:14540'
    conn = mavutil.mavlink_connection(url, source_system=255, source_component=190)
    next_hb = 0.0
    start = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= next_hb:          # 用 MAVLink 2 送心跳，飛控才會跟著切到 MAVLink 2
            next_hb = now + 1
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
        msg = conn.recv_match(type=['EVENT', 'CURRENT_EVENT_SEQUENCE', 'STATUSTEXT'],
                              blocking=True, timeout=0.2)
        if msg is None:
            continue
        t = f'{now - start:7.1f}s'
        kind = msg.get_type()
        if kind == 'EVENT':
            ext, internal = msg.log_levels & 0x0F, msg.log_levels >> 4
            ns, sub = msg.id >> 24, msg.id & 0xFFFFFF
            args = bytes(msg.arguments).rstrip(b'\0').hex() or '-'
            print(f'{t} EVENT  #{msg.sequence:<5} id=0x{msg.id:08x} (元件 {ns}, 子編號 {sub}) '
                  f'給人看={LEVELS[ext]} 寫日誌={LEVELS[internal]} 引數={args}')
        elif kind == 'CURRENT_EVENT_SEQUENCE':
            reset = ' RESET' if msg.flags & 1 else ''
            print(f'{t} 目前最新序號 {msg.sequence}{reset}')
        else:
            text = msg.text
            tail = ' ← 結尾有 tab，新版 QGC 會藏起來' if text.endswith('\t') else ''
            print(f'{t} STATUSTEXT [{msg.severity}] {text.rstrip()}{tail}')


if __name__ == '__main__':
    main()
