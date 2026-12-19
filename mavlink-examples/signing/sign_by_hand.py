"""手算 MAVLink 2 簽名，和 pymavlink 產生的對照"""
import hashlib
import os
import time
from datetime import datetime, timedelta, timezone

from pymavlink.dialects.v20 import common as mavlink2

EPOCH_2015 = datetime(2015, 1, 1, tzinfo=timezone.utc)


def check_signature(frame: bytes, key: bytes):
    """frame：從 0xFD 開始的一整個簽章封包。"""
    if frame[0] != 0xFD or not frame[2] & 0x01:
        raise ValueError("不是 MAVLink 2 簽章封包")
    body_end = 10 + frame[1] + 2            # 標頭 + 內容 + CRC
    link_id = frame[body_end]
    stamp = int.from_bytes(frame[body_end + 1:body_end + 7], "little")
    sent_sig = frame[body_end + 7:body_end + 13]
    mine = hashlib.sha256(key + frame[:body_end + 7]).digest()[:6]
    when = EPOCH_2015 + timedelta(microseconds=stamp * 10)
    return mine == sent_sig, link_id, when


class Sink:
    """pymavlink 要一個有 write() 的物件，這裡什麼都不做。"""
    def write(self, data):
        pass


key = os.urandom(32)
mav = mavlink2.MAVLink(Sink(), srcSystem=255, srcComponent=191)
mav.signing.secret_key = key
mav.signing.link_id = 1
# 現在時間換算成「2015 年起的 10 微秒」
mav.signing.timestamp = int((time.time() - 1420070400) * 100_000)
mav.signing.sign_outgoing = True

frame = mav.heartbeat_encode(6, 8, 0, 0, 0).pack(mav)
print("封包長度", len(frame), "位元組")        # 9 + 12 + 13 = 34
print("正確金鑰：", check_signature(frame, key))
print("錯誤金鑰：", check_signature(frame, os.urandom(32))[0])

tampered = bytearray(frame)
tampered[10] ^= 0x01                           # 改內容的一個位元
print("改過內容：", check_signature(bytes(tampered), key)[0])
