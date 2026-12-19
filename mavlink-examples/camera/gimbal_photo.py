"""用 pymavlink 把雲台轉到朝下並拍一張照片（2026-12-19 在 PX4 v1.17.0 SITL 驗證）"""
import math
import os
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

C = mavutil.mavlink
NAN = float("nan")

master = mavutil.mavlink_connection(
    "udpin:0.0.0.0:14540", source_system=255, source_component=191)
master.wait_heartbeat()
sysid = master.target_system
AP = master.target_component          # 飛控，通常是 1，也是雲台 manager
print(f"連上飛控：系統 {sysid}，元件 {AP}")


def command(comp, cmd, *params):
    """送 COMMAND_LONG，等對應的 COMMAND_ACK，回傳結果碼"""
    p = list(params) + [0] * (7 - len(params))
    master.mav.command_long_send(sysid, comp, cmd, 0, *p)
    deadline = time.time() + 3
    while time.time() < deadline:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
        if ack and ack.command == cmd:
            return ack.result
    return None                           # 沒收到 ACK


# 1. 聽 3 秒心跳，找相機元件
cameras = set()
end = time.time() + 3
while time.time() < end:
    hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
    if hb and hb.get_srcSystem() == sysid and hb.type == C.MAV_TYPE_CAMERA:
        cameras.add(hb.get_srcComponent())
print("找到的相機元件：", sorted(cameras) or "沒有")

# 2. 拿雲台控制權：param1、param2 填自己的系統、元件編號
#    （PX4 v1.17.0 把 -2 當成「飛控自己」，填 -2 之後雲台指令會被拒，2026-12-19 在 SITL 實測）
r = command(AP, C.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            master.source_system, master.source_component, -1, -1, 0, 0, 0)
print("拿控制權：", r)

# 3. 鏡頭朝下：pitch -90 度，yaw 0，速度填 NaN，旗標 0 = 跟著機頭
r = command(AP, C.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, -90, 0, NAN, NAN, 0, 0, 0)
print("轉雲台：", r)
time.sleep(3)                         # 給雲台時間轉過去

st = master.recv_match(type="GIMBAL_DEVICE_ATTITUDE_STATUS", blocking=True, timeout=2)
if st:
    w, x, y, z = st.q
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    print(f"雲台實際俯仰：{pitch:.1f} 度")
else:
    print("沒收到 GIMBAL_DEVICE_ATTITUDE_STATUS，請在 QGC 的 MAVLink Inspector 看")

# 4. 拍一張
if cameras:
    cam = min(cameras)
    r = command(cam, C.MAV_CMD_IMAGE_START_CAPTURE, 0, 0, 1, 0)
    print("拍照指令：", r)
    img = master.recv_match(type="CAMERA_IMAGE_CAPTURED", blocking=True, timeout=5)
    if img:
        print(f"第 {img.image_index} 張，成功={img.capture_result}，"
              f"位置 {img.lat / 1e7:.6f}, {img.lon / 1e7:.6f}，檔案 {img.file_url}")
else:
    # 沒有 v2 相機：請飛控觸發，param5 = 1 拍一張
    r = command(AP, C.MAV_CMD_DO_DIGICAM_CONTROL, 0, 0, 0, 0, 1, 0, 0)
    print("飛控觸發：", r)
    trig = master.recv_match(type="CAMERA_TRIGGER", blocking=True, timeout=5)
    if trig:
        print(f"飛控觸發了第 {trig.seq} 張，時間 {trig.time_usec} 微秒")

# 5. 放掉控制權：param1、param2 填 -3
command(AP, C.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, -3, -3, -1, -1, 0, 0, 0)
print("放掉控制權，結束")
