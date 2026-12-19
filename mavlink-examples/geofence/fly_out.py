#!/usr/bin/env python3
"""起飛後用 Offboard 一直往北飛，看圍欄在哪裡把飛機攔下、它返航到哪裡。
先跑過 fence_rally_upload.py。只在 SITL 用，不要拿真機試。"""
import time

from pymavlink import mavutil

from fence_rally_upload import URL, Link

C = mavutil.mavlink
NAMES = {(4, 2): "TAKEOFF", (4, 3): "HOLD", (4, 5): "RTL", (4, 6): "LAND",
         (6, 0): "OFFBOARD"}


def mode_of(hb):
    main = (hb.custom_mode >> 16) & 0xFF
    sub = (hb.custom_mode >> 24) & 0xFF if main == 4 else 0
    return NAMES.get((main, sub), f"{main}.{sub}")


def set_mode(link, main, sub=0):
    link.m.mav.command_long_send(link.sys, link.comp, C.MAV_CMD_DO_SET_MODE, 0,
                                 C.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub,
                                 0, 0, 0, 0)


def arm(link):
    link.m.mav.command_long_send(link.sys, link.comp, C.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                 1, 0, 0, 0, 0, 0, 0)


def velocity_north(link, speed):
    mask = 0b0000_1101_1100_0111      # 只用速度：忽略位置、加速度、航向、航向角速度
    link.m.mav.set_position_target_local_ned_send(
        0, link.sys, link.comp, C.MAV_FRAME_LOCAL_NED, mask,
        0, 0, 0, speed, 0, 0, 0, 0, 0, 0, 0)


def main():
    link = Link(URL)
    link.wait_autopilot()

    set_mode(link, 4, 2)               # AUTO.TAKEOFF，爬到 MIS_TAKEOFF_ALT
    time.sleep(1)
    arm(link)

    mode, armed, was_armed = None, False, False
    north = east = 0.0
    offboard_requested = False
    climb_done_at = None
    next_sp = 0.0
    while True:
        if (mode in ("HOLD", "OFFBOARD") and climb_done_at is not None
                and time.monotonic() >= next_sp):
            next_sp = time.monotonic() + 0.1
            velocity_north(link, 5.0)  # Offboard 需要持續收到設定點，這裡 10 Hz
        msg = link.recv(["HEARTBEAT", "STATUSTEXT", "LOCAL_POSITION_NED"], timeout=0.1)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "STATUSTEXT":
            print(f"[飛控訊息] {msg.text}")
        elif t == "LOCAL_POSITION_NED":
            north, east = msg.x, msg.y
        elif t == "HEARTBEAT" and msg.get_srcSystem() == link.sys \
                and msg.autopilot != C.MAV_AUTOPILOT_INVALID:
            new_mode = mode_of(msg)
            armed = bool(msg.base_mode & C.MAV_MODE_FLAG_SAFETY_ARMED)
            was_armed = was_armed or armed
            if new_mode != mode:
                mode = new_mode
                print(f"模式 {mode}（北 {north:5.1f} m，東 {east:5.1f} m）")
            if mode == "HOLD" and was_armed and climb_done_at is None:
                climb_done_at = time.monotonic()   # 起飛完成會自動切到 Hold
            if (climb_done_at is not None and not offboard_requested
                    and time.monotonic() - climb_done_at > 1.0):
                set_mode(link, 6)                   # 先送了 1 秒設定點，再切 Offboard
                offboard_requested = True
            if was_armed and not armed:
                print(f"落地上鎖，位置：北 {north:.1f} m，東 {east:.1f} m")
                print("北邊集結點在北 80 m，Home 在 0 m")
                return


if __name__ == "__main__":
    main()
