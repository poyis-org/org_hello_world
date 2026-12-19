#!/usr/bin/env python3
"""心跳監看器：每秒送一次地面站心跳，監看飛控心跳，印出連線狀態與模式變化。
輸入 p 再按 Enter 會停止送心跳（模擬地面站斷線），再輸入一次就恢復。"""
import sys
import threading
import time

from pymavlink import mavutil

URL = "udpin:0.0.0.0:14540"
TIMEOUT = 3.0          # 超過幾秒沒收到飛控心跳就當作斷線
M = mavutil.mavlink

PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO",
            5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED"}
PX4_AUTO = {1: "READY", 2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL",
            6: "LAND", 8: "FOLLOW_TARGET", 9: "PRECLAND", 10: "VTOL_TAKEOFF"}


def px4_mode(custom_mode):
    """把 HEARTBEAT.custom_mode 拆成 PX4 的主模式與子模式。"""
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = PX4_MAIN.get(main, f"main{main}")
    if main == 4:
        name += "." + PX4_AUTO.get(sub, f"sub{sub}")
    return name


sending = threading.Event()
sending.set()


def keyboard():
    for line in sys.stdin:
        if line.strip() == "p":
            if sending.is_set():
                sending.clear()
                print(">>> 停止送心跳（模擬地面站斷線）")
            else:
                sending.set()
                print(">>> 恢復送心跳")


def main():
    conn = mavutil.mavlink_connection(URL, source_system=255, source_component=190)
    threading.Thread(target=keyboard, daemon=True).start()
    start = time.monotonic()
    next_send = 0.0
    last_hb = 0.0
    connected = False
    last_state = None

    while True:
        now = time.monotonic()
        if now >= next_send:                     # 每秒一次，自己的心跳
            next_send = now + 1.0
            if sending.is_set():
                conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID,
                                        0, 0, M.MAV_STATE_ACTIVE)

        msg = conn.recv_match(type=["HEARTBEAT", "STATUSTEXT"],
                              blocking=True, timeout=0.2)
        t = time.monotonic() - start
        if msg is not None and msg.get_type() == "STATUSTEXT":
            print(f"{t:6.1f}s [飛控訊息] {msg.text}")
        elif msg is not None and msg.autopilot != M.MAV_AUTOPILOT_INVALID:
            last_hb = time.monotonic()            # 只認飛控的心跳
            if not connected:
                connected = True
                print(f"{t:6.1f}s 連上系統 {msg.get_srcSystem()}")
            state = (px4_mode(msg.custom_mode),
                     bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED))
            if state != last_state:
                last_state = state
                print(f"{t:6.1f}s 模式 {state[0]}，{'已解鎖' if state[1] else '未解鎖'}")

        if connected and time.monotonic() - last_hb > TIMEOUT:
            connected = False
            print(f"{t:6.1f}s 飛控心跳中斷超過 {TIMEOUT:.0f} 秒，視為斷線")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
