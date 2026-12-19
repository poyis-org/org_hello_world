"""用 pymavlink 送出有簽章的指令（PX4 v1.18 SITL）"""
import hashlib
from pymavlink import mavutil

PASSPHRASE = "換成你在 QGC 輸入的密語"
# QGC 5.1 的文件說它用 SHA-256 把密語變成 32 位元組金鑰，這裡照做
KEY = hashlib.sha256(PASSPHRASE.encode("utf-8")).digest()

REQUEST = mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE
AUTOPILOT_VERSION = 148


def allow_unsigned(mav, msg_id):
    """沒簽名（或簽名錯）的訊息到這裡；回 True 才收。"""
    return msg_id in (
        mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT,
        mavutil.mavlink.MAVLINK_MSG_ID_RADIO_STATUS,
    )


def ask_version(master):
    """送 MAV_CMD_REQUEST_MESSAGE，回傳 COMMAND_ACK 的結果碼或 None。"""
    master.mav.command_long_send(
        master.target_system, master.target_component,
        REQUEST, 0, AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    return None if ack is None else ack.result


# 1. 連線：SITL 會把 MAVLink 送到 14540（給程式用的那條）
master = mavutil.mavlink_connection(
    "udpin:0.0.0.0:14540", source_system=255, source_component=191)

# 2. 開啟簽章：之後送出的每一則都簽，收到的都驗
master.setup_signing(KEY, sign_outgoing=True,
                     allow_unsigned_callback=allow_unsigned)

hb = master.wait_heartbeat(timeout=10)
if hb is None:
    raise SystemExit("收不到心跳：確認 SITL 有在跑")
print(f"找到系統 {master.target_system}，心跳有簽章：{hb.get_signed()}")

# 3. 有簽章：應該收到結果碼 0（ACCEPTED）
print("有簽章的指令，結果：", ask_version(master))

# 4. 關掉自己的簽章再送一次：PX4 會直接丟掉，等不到回覆
master.disable_signing()
print("沒簽章的指令，結果：", ask_version(master))
