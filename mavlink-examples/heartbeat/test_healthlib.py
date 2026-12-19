"""healthlib 的單元測試：python3 -m pytest -v test_healthlib.py（不需要 SITL）"""
from types import SimpleNamespace as NS

import healthlib as h

GOOD_EST = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x100 | 0x200


def est(flags=GOOD_EST, **ratios):
    r = dict(vel_ratio=0.1, pos_horiz_ratio=0.1, pos_vert_ratio=0.1, mag_ratio=0.1)
    r.update(ratios)
    return NS(flags=flags, **r)


def test_sensor_problems_only_enabled_and_unhealthy():
    gps, mag, batt = 0x20, 0x4, 0x2000000
    assert h.sensor_problems(enabled=gps | mag, health=mag) == ["GPS"]
    assert h.sensor_problems(enabled=gps, health=gps | batt) == []
    # PX4：必要但缺少的元件 present=0、enabled=1、health=0，一樣要報出來
    assert h.sensor_problems(enabled=batt, health=0) == ["電池"]


def test_prearm_bit():
    assert h.prearm_ok(h.PREARM_CHECK | 0x20)
    assert not h.prearm_ok(0x20)


def test_estimator_good_has_no_problems():
    assert h.estimator_problems(GOOD_EST, {"速度": 0.2}, h.EST_BAD_PX4) == []


def test_estimator_lost_gps():
    flags = 0x1 | 0x2 | 0x4 | 0x8 | 0x20 | 0x80       # 沒有絕對水平位置、進入定點模式
    px4 = [t for _, t in h.estimator_problems(flags, {}, h.EST_BAD_PX4)]
    assert px4 == ["估測器沒有絕對水平位置"]          # PX4 靜止時也舉 0x80，不算問題
    ap = [t for _, t in h.estimator_problems(flags, {}, h.EST_BAD_AP)]
    assert ap == ["估測器沒有絕對水平位置", "估測器旗標：定點模式（沒有外部位置量測）"]


def test_estimator_ratio_rejected():
    out = h.estimator_problems(GOOD_EST, {"水平位置": 1.3, "高度": 0.99}, h.EST_BAD_PX4)
    assert out == [("warn", "水平位置 創新比 1.30")]


def test_ap_uninitialized_and_glitch_bits():
    msgs = [t for _, t in h.estimator_problems(GOOD_EST | 0x400 | 0x8000, {}, h.EST_BAD_AP)]
    assert msgs == ["估測器旗標：EKF 還沒初始化", "估測器旗標：GPS 跳點"]


def test_gps():
    assert h.gps_problems(3, 10) == []
    assert h.gps_problems(0, 255) == [("error", "GPS 沒有 GPS（衛星 未知 顆）")]
    assert h.gps_problems(1, 3) == [("error", "GPS 沒有定位（衛星 3 顆）")]


def test_assess_px4_all_good():
    last = {
        "HEARTBEAT": NS(system_status=3, base_mode=0),
        "SYS_STATUS": NS(onboard_control_sensors_enabled=0x20 | 0x4,
                         onboard_control_sensors_health=0x20 | 0x4 | h.PREARM_CHECK),
        "ESTIMATOR_STATUS": est(),
        "GPS_RAW_INT": NS(fix_type=3, satellites_visible=10),
    }
    assert h.assess(last) == []


def test_assess_px4_gps_lost_in_flight():
    last = {
        "HEARTBEAT": NS(system_status=5, base_mode=128 | 1),
        "SYS_STATUS": NS(onboard_control_sensors_enabled=0x20, onboard_control_sensors_health=0),
        "ESTIMATOR_STATUS": est(flags=GOOD_EST & ~0x10 | 0x80),
        "GPS_RAW_INT": NS(fix_type=0, satellites_visible=3),
    }
    msgs = [t for _, t in h.assess(last)]
    assert msgs[0] == "心跳 system_status = CRITICAL（失效保護中）"
    assert "GPS不健康" in msgs
    assert "解鎖前檢查沒過" not in msgs          # 已解鎖時不看解鎖前檢查
    assert "GPS 沒有 GPS（衛星 3 顆）" in msgs


def test_assess_ardupilot_ekf_variance():
    last = {"EKF_STATUS_REPORT": NS(flags=GOOD_EST, velocity_variance=0.9, pos_horiz_variance=0.1,
                                    pos_vert_variance=0.1, compass_variance=0.0)}
    assert h.assess(last) == [("warn", "EKF 速度 variance 0.90 ≥ 0.8")]


def test_clipping_increase():
    a = NS(clipping_0=10, clipping_1=0, clipping_2=5)
    b = NS(clipping_0=12, clipping_1=0, clipping_2=5)
    assert h.clipping_increase(None, b) == 0
    assert h.clipping_increase(a, b) == 2
