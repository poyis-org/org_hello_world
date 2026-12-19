"""統計被簽章擋掉的訊息，找出還沒設金鑰的裝置"""
import os
import time
from collections import Counter

from pymavlink import mavutil

KEY_FILE = os.path.expanduser("~/.config/mavlink/vehicle1.key")
ALLOWED = {
    mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT,
    mavutil.mavlink.MAVLINK_MSG_ID_RADIO_STATUS,
}
rejected = Counter()


def allow_unsigned(mav, msg_id):
    """沒簽章或簽錯的封包都會進來這裡。"""
    if msg_id in ALLOWED:
        return True
    rejected[msg_id] += 1
    return False


with open(KEY_FILE) as f:
    key = bytes.fromhex(f.read().strip())

master = mavutil.mavlink_connection("udpin:0.0.0.0:14550",
                                    source_system=255, source_component=192)
master.setup_signing(key, sign_outgoing=True,
                     allow_unsigned_callback=allow_unsigned)

end = time.time() + 30
while time.time() < end:
    master.recv_match(blocking=True, timeout=1)

for msg_id, count in rejected.most_common():
    cls = mavutil.mavlink.mavlink_map.get(msg_id)
    name = cls.msgname if cls else f"未知 ({msg_id})"
    print(f"{name:30s} 被擋 {count} 次")
