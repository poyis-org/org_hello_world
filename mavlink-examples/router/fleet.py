import os, time
os.environ["MAVLINK20"] = "1"   # 一定要在 import pymavlink 之前
from pymavlink import mavutil
C = mavutil.mavlink
m = mavutil.mavlink_connection("udpin:0.0.0.0:14600", source_system=250)

# 1. 聽 5 秒心跳，看有幾架
fleet = set()
end = time.time() + 5
while time.time() < end:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
    if hb and hb.autopilot == C.MAV_AUTOPILOT_PX4:
        fleet.add(hb.get_srcSystem())
print("找到飛機：", sorted(fleet))        # 應該是 [2, 3, 4]

# 2. 先送一次心跳，讓 router 認識我們
m.mav.heartbeat_send(C.MAV_TYPE_GCS, C.MAV_AUTOPILOT_INVALID, 0, 0, 0)

# 3. 只叫 sysid 3 解鎖
ARM = C.MAV_CMD_COMPONENT_ARM_DISARM
m.mav.command_long_send(3, 1, ARM, 0, 1, 0, 0, 0, 0, 0, 0)
ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3,
                   condition=f"COMMAND_ACK.command=={ARM}")
if ack: print("回覆來自 sysid", ack.get_srcSystem(), "結果", ack.result)  # 0 = ACCEPTED
else: print("沒有回音")
