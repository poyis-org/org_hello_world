#!/usr/bin/env python3
"""入門篇：從 MAVLink 這條路看同一架飛機的模式和解鎖狀態，和 hello_dds.py 並排比對。
只聽不送，所以不會被 PX4 當成地面站或機上電腦。

用法（SITL 開著時）：
  pip install pymavlink
  python3 mavlink_watch.py                       # 預設 udpin:0.0.0.0:14540（SITL 給機上電腦的埠）
  python3 mavlink_watch.py udpin:0.0.0.0:14550   # QGC 沒開時也可以聽地面站的埠
同資料夾要有 px4ros.py（只用到模式名稱對照）。
"""
import sys
import time

from pymavlink import mavutil

from px4ros import mode_from_custom

M = mavutil.mavlink


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else 'udpin:0.0.0.0:14540'
    conn = mavutil.mavlink_connection(url)
    last = None
    last_pos = 0.0
    while True:
        msg = conn.recv_match(type=['HEARTBEAT', 'LOCAL_POSITION_NED'],
                              blocking=True, timeout=1.0)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == 'HEARTBEAT':
            if msg.get_srcComponent() != M.MAV_COMP_ID_AUTOPILOT1:
                continue                          # 只看飛控本身的心跳
            armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            now = (msg.custom_mode, armed)
            if now != last:
                last = now
                print(f'[MAVLink] 模式={mode_from_custom(msg.custom_mode)} '
                      f'{"已解鎖" if armed else "未解鎖"}')
        elif time.monotonic() - last_pos >= 1.0:
            last_pos = time.monotonic()
            print(f'[MAVLink] 北 {msg.x:6.2f} m  東 {msg.y:6.2f} m  高 {-msg.z:5.2f} m')


if __name__ == '__main__':
    main()
