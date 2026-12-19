import os
os.environ['MAVLINK20'] = '1'        # PX4 v1.17.0 預設講 MAVLink 2
from pymavlink import mavutil

# 1. 連線：聽 PX4 送來的封包
m = mavutil.mavlink_connection('udpin:0.0.0.0:14540')
m.wait_heartbeat()                   # 收到心跳，才知道對方是誰
print('連上系統', m.target_system)

# 2. 切到 PX4 的 Takeoff 模式
m.set_mode('TAKEOFF')

# 3. 解鎖：指令的每一格都自己填
m.mav.command_long_send(
    m.target_system, m.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,                    # confirmation
    1,                    # param1：1 = 解鎖
    0, 0, 0, 0, 0, 0)     # param2～7 用不到

# 4. 從一堆回覆裡，找出這道指令的 ACK
while True:
    ack = m.recv_match(type='COMMAND_ACK', blocking=True)
    if ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
        break
print('解鎖結果', ack.result)        # 0 = ACCEPTED，飛機開始爬升
