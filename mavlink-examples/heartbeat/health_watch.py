#!/usr/bin/env python3
"""健康監看器：心跳照送，另外請飛控每秒送健康相關訊息，有變化才印出來。
用法：python3 health_watch.py [連線字串] [秒數]，預設 udpin:0.0.0.0:14540、一直跑到 Ctrl-C。"""
import sys
import time

from pymavlink import mavutil

URL = sys.argv[1] if len(sys.argv) > 1 else "udpin:0.0.0.0:14540"
SECONDS = float(sys.argv[2]) if len(sys.argv) > 2 else float("inf")
M = mavutil.mavlink

SENSORS = {0x1: "陀螺儀", 0x2: "加速度計", 0x4: "磁力計", 0x8: "氣壓計", 0x20: "GPS",
           0x8000: "馬達輸出", 0x10000: "遙控接收機", 0x200000: "姿態估測",
           0x1000000: "日誌", 0x2000000: "電池"}
ESTIMATE = {0x1: "姿態", 0x2: "水平速度", 0x10: "絕對水平位置", 0x20: "絕對高度"}
STREAMS = {"SYS_STATUS": 1, "GPS_RAW_INT": 24, "ESTIMATOR_STATUS": 230,
           "EKF_STATUS_REPORT": 193, "VIBRATION": 241}


def summarize(msg):
    """把一則訊息濃縮成一行；同一型訊息這一行沒變就不印。"""
    kind = msg.get_type()
    if kind == "HEARTBEAT":
        armed = "已解鎖" if msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED else "未解鎖"
        return f"{armed}，system_status={M.enums['MAV_STATE'][msg.system_status].name[10:]}"
    if kind == "SYS_STATUS":
        bad = msg.onboard_control_sensors_enabled & ~msg.onboard_control_sensors_health
        names = [n for bit, n in SENSORS.items() if bad & bit] or ["無"]
        prearm = "通過" if msg.onboard_control_sensors_health & 0x10000000 else "沒過"
        return f"不健康：{'、'.join(names)}；解鎖前檢查{prearm}"
    if kind == "GPS_RAW_INT":
        return f"fix_type={msg.fix_type}，衛星 {msg.satellites_visible} 顆"
    if kind in ("ESTIMATOR_STATUS", "EKF_STATUS_REPORT"):     # PX4 送前者，ArduPilot 送後者
        missing = [n for bit, n in ESTIMATE.items() if not msg.flags & bit] or ["無"]
        return f"估測器缺少：{'、'.join(missing)}（flags=0x{msg.flags:04x}）"
    if kind == "VIBRATION":                                   # 振動值會一直跳，只印削頂次數
        return f"加速度計削頂累計 {msg.clipping_0 + msg.clipping_1 + msg.clipping_2} 次"
    return None


def main():
    conn = mavutil.mavlink_connection(URL, source_system=255, source_component=190)
    target = None
    shown = {}
    start = next_send = time.monotonic()
    while time.monotonic() - start < SECONDS:
        now = time.monotonic()
        if now >= next_send:                                  # 地面站心跳：PX4 才會送文字訊息過來
            next_send = now + 1.0
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
        msg = conn.recv_match(blocking=True, timeout=0.2)
        if msg is None or msg.get_type() == "BAD_DATA":
            continue
        t = time.monotonic() - start
        if msg.get_type() == "STATUSTEXT":
            print(f"{t:6.1f}s [飛控訊息] {msg.text}")
            continue
        if msg.get_type() == "HEARTBEAT":
            if msg.autopilot == M.MAV_AUTOPILOT_INVALID:
                continue                                      # 不是飛控
            if target is None:                                # 第一次看到飛控：請它送健康訊息
                target = (msg.get_srcSystem(), msg.get_srcComponent())
                for msg_id in STREAMS.values():
                    conn.mav.command_long_send(*target, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                               msg_id, 1_000_000, 0, 0, 0, 0, 0)
        if target is None or msg.get_srcSystem() != target[0]:
            continue
        line = summarize(msg)
        if line is not None and shown.get(msg.get_type()) != line:
            shown[msg.get_type()] = line
            print(f"{t:6.1f}s {msg.get_type():18s} {line}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
