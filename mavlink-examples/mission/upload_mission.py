import os, time, math, threading
os.environ["MAVLINK20"] = "1"   # 一定要在 import pymavlink 之前
from pymavlink import mavutil
C = mavutil.mavlink

# ① 連線，等心跳；另開一個執行緒每秒報「我是地面站」
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
m.wait_heartbeat()
def beat():
    while True:
        m.mav.heartbeat_send(C.MAV_TYPE_GCS, C.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        time.sleep(1)
threading.Thread(target=beat, daemon=True).start()

# ② 以飛機現在的位置為起點，排一個 30 公尺的正方形
pos = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
lat0, lon0 = pos.lat / 1e7, pos.lon / 1e7
def here(north_m, east_m):         # 公尺 → 經緯度，再乘 1e7 變整數
    lat = lat0 + north_m / 111_320
    lon = lon0 + east_m / (111_320 * math.cos(math.radians(lat0)))
    return int(lat * 1e7), int(lon * 1e7)

REL, MIS = C.MAV_FRAME_GLOBAL_RELATIVE_ALT, C.MAV_FRAME_MISSION
items = [   # (指令, 座標系, 緯度, 經度, 高度)
    (C.MAV_CMD_NAV_TAKEOFF,  REL, *here(0, 0),   20),
    (C.MAV_CMD_NAV_WAYPOINT, REL, *here(30, 0),  20),
    (C.MAV_CMD_NAV_WAYPOINT, REL, *here(30, 30), 20),
    (C.MAV_CMD_NAV_WAYPOINT, REL, *here(0, 30),  20),
    (C.MAV_CMD_NAV_RETURN_TO_LAUNCH, MIS, 0, 0, 0),
]

def send_item(seq):
    cmd, frame, lat, lon, alt = items[seq]
    m.mav.mission_item_int_send(
        m.target_system, m.target_component, seq, frame, cmd,
        0, 1,                  # current, autocontinue
        0, 0, 0, math.nan,     # param1~4（NaN = 航向用預設）
        lat, lon, alt, C.MAV_MISSION_TYPE_MISSION)

# ③ 上傳：先報總數，飛控要哪張就給哪張
m.mav.mission_count_send(m.target_system, m.target_component,
                         len(items), C.MAV_MISSION_TYPE_MISSION)
while True:
    msg = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                       blocking=True, timeout=5)
    if msg is None:
        raise SystemExit("飛控沒回應，上傳中斷")
    if msg.get_type() == "MISSION_ACK":
        print("上傳結果：", msg.type)   # 0 = ACCEPTED
        break
    print("飛控要第", msg.seq, "張")
    send_item(msg.seq)

# ④ 出發：解鎖，再切到 PX4 的 AUTO(4) / MISSION(4)
def cmd(command, *p):
    p = list(p) + [0] * (7 - len(p))
    m.mav.command_long_send(m.target_system, m.target_component, command, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3,
                       condition=f"COMMAND_ACK.command=={command}")
    return ack.result if ack else None   # 0 = ACCEPTED

print("解鎖：", cmd(C.MAV_CMD_COMPONENT_ARM_DISARM, 1))
print("切 Mission：", cmd(C.MAV_CMD_DO_SET_MODE,
                        C.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 4))

# ⑤ 看跑馬燈，直到飛機回家降落、自動上鎖
last = -1
while True:
    msg = m.recv_match(type=["MISSION_CURRENT", "MISSION_ITEM_REACHED", "HEARTBEAT"],
                       blocking=True)
    t = msg.get_type()
    if t == "MISSION_CURRENT" and msg.seq != last:
        last = msg.seq
        print("下一站：seq", last)
    elif t == "MISSION_ITEM_REACHED":
        print("到站：seq", msg.seq)
    elif (t == "HEARTBEAT" and msg.get_srcSystem() == m.target_system
          and last == len(items) - 1
          and not msg.base_mode & C.MAV_MODE_FLAG_SAFETY_ARMED):
        print("落地上鎖，任務完成")
        break
