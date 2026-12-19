#!/usr/bin/env python3
"""SITL 斷線測試：起飛、停送心跳、確認 PX4 先 Hold 再返航、恢復心跳、確認模式不會自己改回來。
需要 mav_link.py 在同一個資料夾；QGC 與其他會送 GCS 心跳的程式都要先關掉。成功結束碼 0。"""
import os
import sys
import time

from mav_link import NAN, Link, M

URL = os.environ.get("MAVLINK_URL", "udpin:0.0.0.0:14540")
DL_LOSS_T = 5          # 秒，COM_DL_LOSS_T 的最小值，讓測試快一點
FAIL_ACT_T = 5.0       # 秒，COM_FAIL_ACT_T 的預設值


def rel_alt(link):
    msg = link.last.get("GLOBAL_POSITION_INT")
    return msg.relative_alt / 1000 if msg else 0.0


def log(kind, detail):
    print(f"{time.strftime('%H:%M:%S')} [{kind}] {detail}")


def main():
    link = Link(URL, on_event=log)
    link.wait(lambda: link.state == Link.CONNECTED, 30, "飛控心跳")
    link.wait(lambda: "HOME_POSITION" in link.last, 60, "HOME_POSITION")

    link.set_param("NAV_DLL_ACT", 2)                       # 2 = Return
    link.set_param("COM_DL_LOSS_T", DL_LOSS_T)
    link.set_param("COM_FAIL_ACT_T", FAIL_ACT_T, M.MAV_PARAM_TYPE_REAL32)
    try:
        link.command(M.MAV_CMD_NAV_TAKEOFF, [NAN, 0, 0, NAN, NAN, NAN, NAN], retry_for=30)
        link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, [1], retry_for=30)
        link.wait(lambda: link.mode == "AUTO.LOITER" and rel_alt(link) > 2.0, 60,
                  "起飛完成、進入 Hold")

        # 先往北飛 40 公尺，讓等一下的返航要花一點時間，不會一下就降落
        pos = link.last["GLOBAL_POSITION_INT"]
        goal_lat = pos.lat + int(40 / 111_320 * 1e7)
        link.command_int(M.MAV_CMD_DO_REPOSITION, M.MAV_FRAME_GLOBAL,
                         [-1, M.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN],
                         goal_lat, pos.lon, pos.alt / 1000)
        link.wait(lambda: abs(link.last["GLOBAL_POSITION_INT"].lat - goal_lat) < 30, 60,
                  "飛到北邊 40 公尺")

        # 1. 停送心跳，量 PX4 多久切到返航
        link.send_heartbeat = False
        t0 = time.monotonic()
        link.wait(lambda: link.mode == "AUTO.RTL", DL_LOSS_T + FAIL_ACT_T + 15,
                  "斷線後切到 AUTO.RTL")
        took = time.monotonic() - t0
        print(f"停送心跳後 {took:.1f} 秒切到返航")
        assert took >= DL_LOSS_T + FAIL_ACT_T - 1, "比 COM_DL_LOSS_T + COM_FAIL_ACT_T 還快，設定沒生效？"

        # 2. 恢復心跳：PX4 會說連線恢復，但模式應該維持返航
        link.send_heartbeat = True
        link.pump(5.0)
        assert link.mode == "AUTO.RTL", f"重連後模式變成 {link.mode}，預期維持 AUTO.RTL"

        # 3. 地面站接手：切回 Hold，再降落
        link.command(M.MAV_CMD_DO_SET_MODE, [M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 3])
        link.wait(lambda: link.mode == "AUTO.LOITER", 10, "接手切回 Hold")
        link.command(M.MAV_CMD_NAV_LAND, [0, 0, 0, NAN, NAN, NAN, NAN])
        link.wait(lambda: not link.armed, 120, "降落並上鎖")
        print("通過")
    finally:
        link.send_heartbeat = True
        link.set_param("NAV_DLL_ACT", 0)                   # 還原，SITL 參數會留到下次開機
        link.set_param("COM_DL_LOSS_T", 10)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"失敗：{exc!r}", file=sys.stderr)
        sys.exit(1)
