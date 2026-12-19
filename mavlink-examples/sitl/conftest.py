"""在每個測試模組開始前啟動一個乾淨的 PX4 SITL（SIH 四軸、無畫面），結束後關掉。"""
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
from pymavlink import mavutil

PX4_DIR = Path(os.environ.get("PX4_DIR", "~/PX4-Autopilot")).expanduser()
BUILD = PX4_DIR / "build" / "px4_sitl_default"
INSTANCE = int(os.environ.get("PX4_INSTANCE", "0"))
SPEED = os.environ.get("PX4_SIM_SPEED_FACTOR", "1")
API_URL = f"udpin:0.0.0.0:{14540 + INSTANCE}"


@pytest.fixture(scope="module")
def px4(tmp_path_factory):
    workdir = BUILD / "rootfs" / str(INSTANCE)
    # 清掉上次留下的參數與任務，每次都從預設狀態開始
    for f in [*workdir.glob("parameters*.bson"), workdir / "dataman"]:
        f.unlink(missing_ok=True)

    env = dict(os.environ,
               PX4_SIM_MODEL="sihsim_quadx",
               PX4_SIMULATOR="sihsim",
               HEADLESS="1",
               PX4_SIM_SPEED_FACTOR=SPEED)
    log_path = tmp_path_factory.mktemp("px4") / "px4.log"
    log = open(log_path, "w")
    proc = subprocess.Popen(
        [str(BUILD / "bin" / "px4"), "-d", "-i", str(INSTANCE)],
        env=env, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)  # 自成一個行程群組，收的時候一起收

    yield {"proc": proc, "url": API_URL, "log": log_path, "workdir": workdir}

    os.killpg(proc.pid, signal.SIGINT)  # PX4 收到 SIGINT 會正常關機
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    log.close()


@pytest.fixture
def mav(px4):
    """每個測試自己開一條連線，用完就關，讓出 UDP 埠給下一個程式。"""
    conn = mavutil.mavlink_connection(px4["url"])
    if conn.wait_heartbeat(timeout=60) is None:
        pytest.fail(f"PX4 沒有心跳，請看 {px4['log']}")
    yield conn
    conn.close()
    time.sleep(0.5)
