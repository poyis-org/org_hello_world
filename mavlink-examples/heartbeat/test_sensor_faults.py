#!/usr/bin/env python3
"""SITL 感測器故障測試（PX4 SIH）：在地面和空中各讓 GPS 失去定位一次，記下健康訊息、
文字訊息和模式依序怎麼變。需要 mav_link.py、healthlib.py 在同一個資料夾；結束碼 0 = 跑完。

SIH 的模擬 GPS 只要 SIM_GPS_USED 小於 4 就回報「沒有定位」（fix_type 0、誤差 100 m），
訊息照送；這樣不用改韌體就能模擬「GPS 還在、但定位沒了」。"""
import os
import sys
import time

import healthlib
from mav_link import NAN, Link, M

URL = os.environ.get("MAVLINK_URL", "udpin:0.0.0.0:14540")
HEALTH_MSGS = {"SYS_STATUS": 1, "GPS_RAW_INT": 24, "ESTIMATOR_STATUS": 230, "VIBRATION": 241}
T0 = time.monotonic()
shown = set()                                            # 目前印出來、還沒消失的問題


def log(kind, detail):
    print(f"{time.monotonic() - T0:7.1f}s [{kind}] {detail}")


def watch(link, seconds, stop=None):
    """pump 一段時間，健康問題有出現或消失就印出來；stop() 為真就提早結束。"""
    global shown
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.pump(0.5)
        now = set(healthlib.assess(link.last))
        for level, text in sorted(now - shown):
            log("+" + level, text)
        for level, text in sorted(shown - now):
            log("-" + level, text)
        shown = now
        if stop and stop():
            return True
    return False


def gps_fix(link):
    msg = link.last.get("GPS_RAW_INT")
    return msg.fix_type if msg else -1


def has_abs_pos(link):
    est = link.last.get("ESTIMATOR_STATUS")
    return bool(est and est.flags & M.ESTIMATOR_POS_HORIZ_ABS)


def ready_again(link):
    """GPS 有 3D 定位、估測器有絕對位置、解鎖前檢查通過。"""
    ss = link.last.get("SYS_STATUS")
    return (gps_fix(link) >= 3 and has_abs_pos(link)
            and ss is not None and healthlib.prearm_ok(ss.onboard_control_sensors_health))


def main():
    link = Link(URL, on_event=log)
    link.wait(lambda: link.state == Link.CONNECTED, 30, "飛控心跳")
    link.wait(lambda: "HOME_POSITION" in link.last, 60, "HOME_POSITION")
    for msg_id in HEALTH_MSGS.values():                  # 每秒一則，看得清楚就好
        link.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, [msg_id, 1_000_000])
    print("== 0. 正常狀態")
    watch(link, 5)
    try:
        print("== 1. 地面：GPS 失去定位，再試著解鎖")
        link.set_param("SIM_GPS_USED", 0)
        watch(link, 20)
        try:
            link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, [1])
            log("arm", "解鎖成功（GPS 檢查只是警告），馬上上鎖")
            link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, [0])
        except RuntimeError as exc:
            log("arm", f"解鎖被拒絕：{exc}")
        watch(link, 3)
        link.set_param("SIM_GPS_USED", 10)
        ok = watch(link, 90, lambda: ready_again(link))
        log("gps", "恢復，可以解鎖" if ok else "90 秒內沒有恢復")

        print("== 2. 空中：懸停時 GPS 失去定位")
        link.command(M.MAV_CMD_NAV_TAKEOFF, [NAN, 0, 0, NAN, NAN, NAN, NAN], retry_for=30)
        link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, [1], retry_for=30)
        link.wait(lambda: link.mode == "AUTO.LOITER" and link.armed, 60, "起飛完成、進入 Hold")
        watch(link, 5)
        mode_before = link.mode
        link.set_param("SIM_GPS_USED", 0)
        t_fail = time.monotonic()
        changed = watch(link, 90, lambda: link.mode != mode_before)
        took = time.monotonic() - t_fail
        log("result", f"GPS 失去定位後 {took:.1f} 秒模式變成 {link.mode}" if changed
                      else "90 秒內模式沒有改變")
        watch(link, 15)
        assert gps_fix(link) < 3, "GPS_RAW_INT 應該回報沒有定位"
    finally:
        print("== 3. 恢復 GPS、降落")
        link.set_param("SIM_GPS_USED", 10)
        if link.armed:
            try:
                link.command(M.MAV_CMD_NAV_LAND, [0, 0, 0, NAN, NAN, NAN, NAN])
            except RuntimeError as exc:
                log("land", f"降落指令被拒絕（{exc}），等它自己落地")
            watch(link, 150, lambda: not link.armed)
    print("跑完" if not link.armed else "還沒上鎖")
    return 0 if not link.armed else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"失敗：{exc!r}", file=sys.stderr)
        sys.exit(1)
