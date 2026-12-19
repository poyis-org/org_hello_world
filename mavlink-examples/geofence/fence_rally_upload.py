#!/usr/bin/env python3
"""上傳地理圍欄和集結點到 PX4（SITL），並把越界動作設成返航。

圍欄（以 Home 為中心）：
  - 邊長 200 m 的正方形，只能在裡面飛（inclusion）
  - 東邊 60 m 處半徑 20 m 的圓，不能飛進去（exclusion）
集結點：正北 80 m、正南 80 m 各一個。
"""
import math
import struct
import time

from pymavlink import mavutil

URL = "udpin:0.0.0.0:14540"
C = mavutil.mavlink


class Link:
    """包一層連線：等待訊息的同時，每秒送一次地面站心跳。"""

    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.next_hb = 0.0

    def recv(self, types, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if time.monotonic() >= self.next_hb:
                self.next_hb = time.monotonic() + 1.0
                self.m.mav.heartbeat_send(C.MAV_TYPE_GCS, C.MAV_AUTOPILOT_INVALID,
                                          0, 0, C.MAV_STATE_ACTIVE)
            msg = self.m.recv_match(type=types, blocking=True, timeout=0.2)
            if msg is not None:
                return msg
        return None

    def wait_autopilot(self):
        """等到飛控的心跳（autopilot 不是 INVALID），記下它的編號。"""
        while True:
            hb = self.recv("HEARTBEAT", timeout=10)
            if hb is None:
                raise SystemExit("10 秒內沒收到飛控心跳")
            if hb.autopilot != C.MAV_AUTOPILOT_INVALID:
                self.sys, self.comp = hb.get_srcSystem(), hb.get_srcComponent()
                return


def set_param_int(link, name, value):
    """設定 INT32 參數。PX4 把整數的位元組原封不動塞進 float 欄位。"""
    as_float = struct.unpack("<f", struct.pack("<i", value))[0]
    for _ in range(3):
        link.m.mav.param_set_send(link.sys, link.comp, name.encode(), as_float,
                                  C.MAV_PARAM_TYPE_INT32)
        msg = link.recv("PARAM_VALUE", timeout=2)
        while msg is not None and msg.param_id != name:
            msg = link.recv("PARAM_VALUE", timeout=2)
        if msg is not None:
            got = struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
            print(f"{name} = {got}")
            return got == value
    return False


def upload(link, items, mission_type):
    """任務協定上傳：先報張數，飛控要哪張就給哪張，最後收 MISSION_ACK。
    items 的每一張是 (指令, 座標系, param1, 緯度×1e7, 經度×1e7, 高度)。"""
    link.m.mav.mission_count_send(link.sys, link.comp, len(items), mission_type)
    while True:
        msg = link.recv(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"])
        if msg is None:
            raise SystemExit("飛控沒回應，上傳中斷")
        if msg.mission_type != mission_type:
            continue                      # 別的抽屜的訊息，不是在跟我們講話
        if msg.get_type() == "MISSION_ACK":
            return msg.type               # 0 = MAV_MISSION_ACCEPTED
        cmd, frame, p1, lat, lon, alt = items[msg.seq]
        link.m.mav.mission_item_int_send(
            link.sys, link.comp, msg.seq, frame, cmd,
            0, 1,                         # current, autocontinue
            p1, 0, 0, 0,                  # param1~4
            lat, lon, alt, mission_type)


def main():
    link = Link(URL)
    link.wait_autopilot()
    home = link.recv("HOME_POSITION", timeout=10)
    if home is None:
        # PX4 預設會定期送 HOME_POSITION；收不到就主動要一次
        link.m.mav.command_long_send(link.sys, link.comp, C.MAV_CMD_REQUEST_MESSAGE, 0,
                                     C.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
        home = link.recv("HOME_POSITION", timeout=5)
    if home is None:
        raise SystemExit("拿不到 Home 位置；GPS 定位好了嗎？")
    lat0, lon0 = home.latitude / 1e7, home.longitude / 1e7

    def here(north_m, east_m):
        lat = lat0 + north_m / 111_320
        lon = lon0 + east_m / (111_320 * math.cos(math.radians(lat0)))
        return int(lat * 1e7), int(lon * 1e7)

    G = C.MAV_FRAME_GLOBAL
    REL = C.MAV_FRAME_GLOBAL_RELATIVE_ALT
    square = [here(100, -100), here(100, 100), here(-100, 100), here(-100, -100)]
    fence = [(C.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, G, len(square), lat, lon, 0)
             for lat, lon in square]
    fence.append((C.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, G, 20, *here(0, 60), 0))

    rally = [(C.MAV_CMD_NAV_RALLY_POINT, REL, 0, *here(80, 0), 0),
             (C.MAV_CMD_NAV_RALLY_POINT, REL, 0, *here(-80, 0), 0)]

    print("圍欄上傳：", upload(link, fence, C.MAV_MISSION_TYPE_FENCE))
    print("集結點上傳：", upload(link, rally, C.MAV_MISSION_TYPE_RALLY))

    set_param_int(link, "GF_ACTION", 3)   # 越界時返航
    set_param_int(link, "RTL_TYPE", 0)    # 返航到 Home 或集結點，哪個近去哪個

    # 看看 PX4 有沒有用 STATUSTEXT 抱怨什麼
    end = time.monotonic() + 3
    while time.monotonic() < end:
        msg = link.recv("STATUSTEXT", timeout=0.5)
        if msg is not None:
            print("[飛控訊息]", msg.text)


if __name__ == "__main__":
    main()
