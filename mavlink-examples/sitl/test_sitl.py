"""PX4 SITL 的基本行為測試。需要 sitl_smoke.py 放在同一個資料夾。"""
import os
import subprocess
import sys
from pathlib import Path

import pytest
from pymavlink import mavutil

from sitl_smoke import command, wait_for

M = mavutil.mavlink
HERE = Path(__file__).parent


def test_autopilot_version(mav):
    # 不等 ACK：回覆的訊息可能比 ACK 先到，等 ACK 會把它略過
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              M.MAV_CMD_REQUEST_MESSAGE, 0,
                              M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    ver = wait_for(mav, "AUTOPILOT_VERSION", timeout=5).flight_sw_version
    assert (ver >> 24 & 0xFF, ver >> 16 & 0xFF) == (1, 17)


def set_param(mav, name, value):
    mav.mav.param_set_send(mav.target_system, mav.target_component,
                           name.encode(), value, M.MAV_PARAM_TYPE_REAL32)
    return wait_for(mav, "PARAM_VALUE", lambda m: m.param_id == name, timeout=5)


def test_param_round_trip(mav):
    try:
        assert set_param(mav, "MIS_TAKEOFF_ALT", 5.0).param_value == pytest.approx(5.0)
    finally:
        set_param(mav, "MIS_TAKEOFF_ALT", 2.5)


def test_motor_failure_injection_ack(mav):
    # 101 = 馬達，1 = 關掉，第三個參數 1 = 1 號馬達（0 代表全部）
    command(mav, M.MAV_CMD_INJECT_FAILURE, [101, 1, 1])
    command(mav, M.MAV_CMD_INJECT_FAILURE, [101, 0, 1])  # 0 = 恢復正常


# 前面各篇的範例：每支都要讀 MAVLINK_URL，成功時結束碼 0
EXAMPLES = [
    HERE / "sitl_smoke.py",
    # HERE / "examples" / "mission_upload.py",
    # HERE / "examples" / "param_dump.py",
]


@pytest.mark.parametrize("script", EXAMPLES, ids=lambda p: p.name)
def test_example_script(px4, script):
    env = dict(os.environ, MAVLINK_URL=px4["url"])
    result = subprocess.run([sys.executable, str(script)], env=env,
                            capture_output=True, text=True, timeout=300)
    assert result.returncode == 0, result.stdout + result.stderr
