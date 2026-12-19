import os, time
os.environ["MAVLINK20"] = "1"   # 一定要在 import pymavlink 之前
from pymavlink import mavutil

# ① 連線（ArduPilot 換成 MAVProxy 轉出的埠）
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540")

last_beat = 0
def beat():                      # 每秒寄一次「我是地面站」
    global last_beat
    if time.time() - last_beat >= 1:
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                             mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        last_beat = time.time()

def cmd(command, *params):       # 寄 COMMAND_LONG，等 COMMAND_ACK
    beat()
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component,
                            command, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3,
                       condition=f"COMMAND_ACK.command=={command}")
    return ack.result if ack else None   # 0 = ACCEPTED

# ② 等心跳
m.wait_heartbeat()
print("連上了：sysid", m.target_system, "compid", m.target_component)

# ③ 請飛控每 0.1 秒寄一次 ATTITUDE（msgid 30，間隔單位是微秒）
cmd(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 30, 100000)

# ④ 讀 5 秒
end = time.time() + 5
while time.time() < end:
    beat()
    att = m.recv_match(type="ATTITUDE", blocking=True, timeout=1)
    if att:
        print(f"roll={att.roll:+.2f}  pitch={att.pitch:+.2f}")

# ⑤ 解鎖，2 秒後上鎖
print("解鎖：", cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1))
time.sleep(2)
print("上鎖：", cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0))
