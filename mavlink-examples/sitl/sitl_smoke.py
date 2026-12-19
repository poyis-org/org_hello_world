#!/usr/bin/env python3
"""SITL 冒煙測試：起飛到約 2.5 公尺、降落、等上鎖。成功結束碼 0，失敗 1。"""
import math
import os
import sys
import time

from pymavlink import mavutil

URL = os.environ.get("MAVLINK_URL", "udpin:0.0.0.0:14540")
M = mavutil.mavlink


def wait_for(conn, msg_type, cond=lambda m: True, timeout=60.0):
    """等到一則符合條件的訊息，逾時就丟例外。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = conn.recv_match(type=msg_type, blocking=True, timeout=1)
        if msg is not None and cond(msg):
            return msg
    raise TimeoutError(f"{timeout:.0f} 秒內等不到 {msg_type}")


def command(conn, cmd, params, retry_for=0.0):
    """送 COMMAND_LONG 並等 ACK；暫時被拒時在 retry_for 秒內重試。"""
    p = list(params) + [0.0] * (7 - len(params))
    deadline = time.monotonic() + retry_for
    while True:
        conn.mav.command_long_send(conn.target_system, conn.target_component,
                                   cmd, 0, *p)
        ack = wait_for(conn, "COMMAND_ACK", lambda m: m.command == cmd, timeout=5)
        if ack.result == M.MAV_RESULT_ACCEPTED:
            return
        if ack.result == M.MAV_RESULT_TEMPORARILY_REJECTED and time.monotonic() < deadline:
            time.sleep(1)
            continue
        raise RuntimeError(f"指令 {cmd} 被拒絕，result={ack.result}")


def is_autopilot_heartbeat(conn, m):
    return (m.get_srcSystem() == conn.target_system
            and m.autopilot != M.MAV_AUTOPILOT_INVALID)


def main():
    conn = mavutil.mavlink_connection(URL)
    if conn.wait_heartbeat(timeout=30) is None:
        raise TimeoutError("30 秒內沒收到 HEARTBEAT，PX4 有在跑嗎？")
    print(f"連上系統 {conn.target_system}")

    wait_for(conn, "HOME_POSITION", timeout=60)  # 有 home 才代表定位好了
    print("home 已設定")

    nan = math.nan
    # 先切起飛模式再解鎖，跟 pxh 的 commander takeoff 同順序
    command(conn, M.MAV_CMD_NAV_TAKEOFF, [nan, 0, 0, nan, nan, nan, nan], retry_for=30)
    command(conn, M.MAV_CMD_COMPONENT_ARM_DISARM, [1], retry_for=30)
    print("已解鎖，起飛中")

    wait_for(conn, "GLOBAL_POSITION_INT", lambda m: m.relative_alt > 2000, timeout=60)
    print("高度超過 2 公尺")

    command(conn, M.MAV_CMD_NAV_LAND, [0, 0, 0, nan, nan, nan, nan])
    wait_for(conn, "EXTENDED_SYS_STATE",
             lambda m: m.landed_state == M.MAV_LANDED_STATE_ON_GROUND, timeout=90)
    wait_for(conn, "HEARTBEAT",
             lambda m: is_autopilot_heartbeat(conn, m)
             and not m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED, timeout=30)
    print("已降落並上鎖：通過")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # 任何錯誤都算測試失敗
        print(f"失敗：{exc}", file=sys.stderr)
        sys.exit(1)
