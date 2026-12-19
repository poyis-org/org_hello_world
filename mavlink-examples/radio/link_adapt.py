#!/usr/bin/env python3
"""依鏈路品質自動調整遙測頻率的地面端程式。

每秒做一次：
  1. 用 RADIO_STATUS 算兩端的衰落餘量（取較差的那端）與地面電台緩衝區剩多少。
  2. 用飛控訊息的序號算這一秒的丟包率。
  3. 判斷 GOOD / FAIR / POOR（變差兩秒就降級，變好要連續五秒才升一級）。
  4. 等級改變時，用 MAV_CMD_SET_MESSAGE_INTERVAL 把一組訊息調到該等級的頻率。
結束（Ctrl-C）時把這些訊息改回模式預設頻率。

用法：
  python3 link_adapt.py udpin:0.0.0.0:14551        # 搭配 link_sim.py
  python3 link_adapt.py /dev/ttyUSB0 57600          # 真的 SiK 地面電台
"""
import sys
import time

from pymavlink import mavutil

from linkq import (FAIR, GOOD, LEVEL_NAMES, POOR, SIK_COMPID, SIK_SYSID, QualityGovernor,
                   SeqLossTracker, classify, fade_margin_db)

M = mavutil.mavlink

# 各等級要的頻率（Hz）。HEARTBEAT 不在表裡：它固定 1 Hz，不要動。
TIERS = {
    GOOD: {"ATTITUDE": 10, "GLOBAL_POSITION_INT": 5, "VFR_HUD": 4, "GPS_RAW_INT": 2, "SYS_STATUS": 1},
    FAIR: {"ATTITUDE": 4, "GLOBAL_POSITION_INT": 2, "VFR_HUD": 2, "GPS_RAW_INT": 1, "SYS_STATUS": 1},
    POOR: {"ATTITUDE": 1, "GLOBAL_POSITION_INT": 1, "VFR_HUD": 0.5, "GPS_RAW_INT": 0.5, "SYS_STATUS": 0.5},
}
MSG_ID = {name: getattr(M, f"MAVLINK_MSG_ID_{name}") for name in TIERS[GOOD]}


class LinkAdapter:
    def __init__(self, conn):
        self.conn = conn
        self.target = None                 # (sysid, compid) of the autopilot
        self.loss = SeqLossTracker()
        self.radio = None
        self.radio_time = 0.0
        self.gov = QualityGovernor(down_after=2, up_after=5)
        self.next_hb = 0.0

    # ---- 收訊息：任何等待迴圈都走這裡，才不會漏算序號 ----
    def pump(self, timeout):
        now = time.monotonic()
        if now >= self.next_hb:
            self.next_hb = now + 1
            self.conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
        msg = self.conn.recv_match(blocking=True, timeout=timeout)
        if msg is None or msg.get_type() == "BAD_DATA":
            return None
        src = (msg.get_srcSystem(), msg.get_srcComponent())
        if msg.get_type() == "RADIO_STATUS":
            if src == (SIK_SYSID, SIK_COMPID):
                self.radio, self.radio_time = msg, time.monotonic()
            return msg
        if msg.get_type() == "HEARTBEAT" and self.target is None \
                and msg.autopilot != M.MAV_AUTOPILOT_INVALID:
            self.target = src
            print(f"找到飛控：系統 {src[0]} 元件 {src[1]}")
        if src == self.target:
            self.loss.update(src, msg.get_seq())
        return msg

    # ---- 設定一則訊息的頻率，等 ACK，最多試三次 ----
    def set_rate(self, name, hz):
        interval = 0 if hz == 0 else int(1e6 / hz)     # 0 = 回到模式預設
        for _ in range(3):
            self.conn.mav.command_long_send(self.target[0], self.target[1],
                                            M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                            MSG_ID[name], interval, 0, 0, 0, 0, 0)
            deadline = time.monotonic() + 0.7
            while time.monotonic() < deadline:
                msg = self.pump(0.1)
                if msg is not None and msg.get_type() == "COMMAND_ACK" \
                        and msg.command == M.MAV_CMD_SET_MESSAGE_INTERVAL:
                    return msg.result == M.MAV_RESULT_ACCEPTED
        return False

    def apply(self, level):
        bad = [n for n, hz in TIERS[level].items() if not self.set_rate(n, hz)]
        note = f"（沒收到 ACK：{', '.join(bad)}）" if bad else ""
        print(f">>> 套用 {LEVEL_NAMES[level]} 的頻率{note}")

    def restore(self):
        for name in TIERS[GOOD]:
            self.set_rate(name, 0)
        print(">>> 已改回模式預設頻率")

    # ---- 主迴圈 ----
    def run(self):
        print("等飛控心跳…")
        while self.target is None:
            self.pump(0.5)
        self.loss.window()                            # 歸零，從現在開始算
        self.apply(self.gov.level)
        next_eval = time.monotonic() + 1
        while True:
            self.pump(0.1)
            if time.monotonic() < next_eval:
                continue
            next_eval += 1
            got, lost, loss = self.loss.window()
            margin = txbuf = None
            if self.radio is not None and time.monotonic() - self.radio_time < 5:
                r = self.radio
                margin = min(fade_margin_db(r.rssi, r.noise), fade_margin_db(r.remrssi, r.remnoise))
                txbuf = r.txbuf
            instant = classify(margin, loss, txbuf)
            changed = self.gov.update(instant)
            m = f"{margin:5.1f}dB" if margin is not None else "  -   "
            t = f"{txbuf:3d}%" if txbuf is not None else "  - "
            print(f"收 {got:3d} 丟 {lost:3d} ({100 * loss:4.1f}%)  餘量 {m}  txbuf {t}"
                  f"  這秒 {LEVEL_NAMES[instant]:4s}  目前 {LEVEL_NAMES[self.gov.level]}")
            if changed:
                self.apply(self.gov.level)


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else "udpin:0.0.0.0:14551"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 57600
    conn = mavutil.mavlink_connection(url, baud=baud, source_system=255, source_component=190)
    adapter = LinkAdapter(conn)
    try:
        adapter.run()
    except KeyboardInterrupt:
        if adapter.target is not None:
            adapter.restore()


if __name__ == "__main__":
    main()
