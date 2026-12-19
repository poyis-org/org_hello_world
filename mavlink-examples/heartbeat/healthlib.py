"""把飛控送來的健康相關訊息翻成「哪裡不對」的清單。只用數字運算，不需要 pymavlink。

assess(last) 吃「各型訊息最新一則」的字典（mav_link.Link.last 就是這種格式），
回傳 [(等級, 說明)]，等級是 "error" 或 "warn"。PX4 看 ESTIMATOR_STATUS，
ArduPilot 看 EKF_STATUS_REPORT，兩者都看 HEARTBEAT、SYS_STATUS、GPS_RAW_INT、VIBRATION。
"""

# MAV_SYS_STATUS_SENSOR 位元（common.xml），只列常用的
SENSORS = {
    0x1: "陀螺儀", 0x2: "加速度計", 0x4: "磁力計", 0x8: "氣壓計", 0x10: "空速計",
    0x20: "GPS", 0x40: "光流", 0x80: "視覺定位", 0x800: "姿態控制",
    0x4000: "水平位置控制", 0x8000: "馬達輸出", 0x10000: "遙控接收機",
    0x100000: "圍欄", 0x200000: "姿態估測（AHRS）", 0x1000000: "日誌", 0x2000000: "電池",
}
PREARM_CHECK = 0x10000000

# ESTIMATOR_STATUS_FLAGS（common）與 EKF_STATUS_FLAGS（ardupilotmega）前 10 位元相同
EST_GOOD = {0x1: "姿態", 0x2: "水平速度", 0x4: "垂直速度", 0x8: "相對水平位置",
            0x10: "絕對水平位置", 0x20: "絕對高度"}
# PX4 在「靜止不動」時也會舉 0x80（定點模式），所以 PX4 不把它當問題
EST_BAD_PX4 = {0x400: "GPS 跳點", 0x800: "加速度計異常"}
EST_BAD_AP = {0x80: "定點模式（沒有外部位置量測）", 0x400: "EKF 還沒初始化", 0x8000: "GPS 跳點"}

GPS_FIX = {0: "沒有 GPS", 1: "沒有定位", 2: "2D", 3: "3D", 4: "DGPS",
           5: "RTK 浮點", 6: "RTK 固定", 7: "靜態", 8: "PPP"}
MAV_STATE_BAD = {5: "CRITICAL（失效保護中）", 6: "EMERGENCY", 8: "FLIGHT_TERMINATION"}


def sensor_problems(enabled, health):
    """SYS_STATUS：有啟用（或該有卻沒有）但不健康的元件。"""
    bad = enabled & ~health
    return [name for bit, name in SENSORS.items() if bad & bit]


def prearm_ok(health):
    """PX4 只在 health 填這一位，ArduPilot 三個欄位都填；看 health 就夠了。"""
    return bool(health & PREARM_CHECK)


def estimator_problems(flags, ratios, bad_flags, need=0x3F):
    """flags：ESTIMATOR_STATUS.flags 或 EKF_STATUS_REPORT.flags；
    ratios：{名稱: 創新檢定比}，≥ 1 代表量測被拒絕。"""
    out = [("error", f"估測器沒有{name}") for bit, name in EST_GOOD.items()
           if need & bit and not flags & bit]
    out += [("error", f"估測器旗標：{name}") for bit, name in bad_flags.items() if flags & bit]
    out += [("warn", f"{name} 創新比 {v:.2f}") for name, v in ratios.items() if v >= 1.0]
    return out


def gps_problems(fix_type, satellites):
    if fix_type < 3:
        sats = "未知" if satellites == 255 else satellites
        return [("error", f"GPS {GPS_FIX.get(fix_type, fix_type)}（衛星 {sats} 顆）")]
    return []


def assess(last, ekf_thresh=0.8):
    """last：{訊息型別: 最新一則}。回傳 [(等級, 說明)]，空清單代表沒看到問題。"""
    out = []
    hb = last.get("HEARTBEAT")
    if hb is not None and hb.system_status in MAV_STATE_BAD:
        out.append(("error", f"心跳 system_status = {MAV_STATE_BAD[hb.system_status]}"))
    ss = last.get("SYS_STATUS")
    if ss is not None:
        out += [("error", f"{name}不健康") for name in
                sensor_problems(ss.onboard_control_sensors_enabled, ss.onboard_control_sensors_health)]
        if not prearm_ok(ss.onboard_control_sensors_health) and not (hb and hb.base_mode & 128):
            out.append(("warn", "解鎖前檢查沒過"))
    est = last.get("ESTIMATOR_STATUS")              # PX4
    if est is not None:
        out += estimator_problems(est.flags, {"速度": est.vel_ratio, "水平位置": est.pos_horiz_ratio,
                                              "高度": est.pos_vert_ratio, "航向": est.mag_ratio},
                                  EST_BAD_PX4)
    ekf = last.get("EKF_STATUS_REPORT")             # ArduPilot：variance 欄位是開根號的檢定比
    if ekf is not None:
        out += estimator_problems(ekf.flags, {}, EST_BAD_AP)
        for name, v in (("速度", ekf.velocity_variance), ("水平位置", ekf.pos_horiz_variance),
                        ("高度", ekf.pos_vert_variance), ("羅盤", ekf.compass_variance)):
            if v >= ekf_thresh:
                out.append(("warn", f"EKF {name} variance {v:.2f} ≥ {ekf_thresh}"))
    gps = last.get("GPS_RAW_INT")
    if gps is not None:
        out += gps_problems(gps.fix_type, gps.satellites_visible)
    return out


def clipping_increase(prev, cur):
    """VIBRATION 的 clipping_0..2 是累計次數，兩則相減才看得出「現在」有沒有在削頂。"""
    if prev is None:
        return 0
    return sum(max(0, getattr(cur, f"clipping_{i}") - getattr(prev, f"clipping_{i}")) for i in range(3))
