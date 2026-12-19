"""產生隨機金鑰、從 USB 佈建到 PX4 v1.18，再驗證"""
import os
import secrets
import sys
import time

from pymavlink import mavutil

KEY_FILE = os.path.expanduser("~/.config/mavlink/vehicle1.key")
PORT = "/dev/ttyACM0"          # 飛控的 USB；Windows 例如 "COM5"


def now_stamp():
    """目前時間換算成 2015 年起的 10 微秒。"""
    return int((time.time() - 1420070400) * 100_000)


def save_key(key: bytes):
    os.makedirs(os.path.dirname(KEY_FILE), mode=0o700, exist_ok=True)
    # O_EXCL：檔案已經存在就報錯，避免蓋掉還在用的金鑰
    fd = os.open(KEY_FILE, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(key.hex())


key = secrets.token_bytes(32)
save_key(key)

master = mavutil.mavlink_connection(PORT, source_system=255,
                                    source_component=191)
master.wait_heartbeat(timeout=10)
if master.motors_armed():
    sys.exit("飛機解鎖中，PX4 會拒收，請先上鎖")

# 飛機已經有金鑰時，要先 master.setup_signing(舊金鑰) 再送這一行
master.mav.setup_signing_send(master.target_system, master.target_component,
                              list(key), now_stamp())
master.setup_signing(key, sign_outgoing=True)

master.mav.command_long_send(master.target_system, master.target_component,
                             mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                             148, 0, 0, 0, 0, 0, 0)   # 148 = AUTOPILOT_VERSION
ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
    print("成功，金鑰存在", KEY_FILE)
else:
    print("沒收到接受的回應，PX4 可能沒收下金鑰")
