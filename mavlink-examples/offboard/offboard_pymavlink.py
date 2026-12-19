import time
from pymavlink import mavutil

POS_YAW = 2552   # 只用 x, y, z 和偏航
RATE_HZ = 20     # 串流頻率
STALE_S = 0.5    # 目標點超過這麼久沒更新，就當作演算法卡住

m = mavutil.mavlink_connection('udpin:0.0.0.0:14540')
m.wait_heartbeat()
t0 = time.monotonic()

def cmd(command, p1=0, p2=0, p3=0):
    m.mav.command_long_send(m.target_system, m.target_component,
                            command, 0, p1, p2, p3, 0, 0, 0, 0)

def send_target(x, y, z, yaw):
    m.mav.set_position_target_local_ned_send(
        int((time.monotonic() - t0) * 1000),
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, POS_YAW,
        x, y, z, 0, 0, 0, 0, 0, 0, yaw, 0)

def planner(t):
    # 你的演算法。算不出新目標點就回傳 None。
    return (0.0, 0.0, -3.0, 0.0) if t < 20 else None

target, target_time = (0.0, 0.0, -3.0, 0.0), time.monotonic()
start, tick = time.monotonic(), 0

while True:
    now = time.monotonic()
    new = planner(now - start)
    if new is not None:
        target, target_time = new, now

    if now - target_time > STALE_S:        # 看門狗
        cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 4, 3)   # 切到 Hold
        print('目標點過期，切到 Hold')
        break

    send_target(*target)                   # 每一圈都送，這就是串流
    if tick % RATE_HZ == 0:                # 一秒一次心跳
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                             mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    if tick == 2 * RATE_HZ:                # 先送 2 秒，再切模式、解鎖
        cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 6)
        cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    tick += 1
    time.sleep(1 / RATE_HZ)
