import os
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

m = mavutil.mavlink_connection("udpin:0.0.0.0:14600", dialect="mydrone")
while True:
    msg = m.recv_match(type="BATTERY_MINI", blocking=True)
    pct = "未知" if msg.remaining == 255 else f"{msg.remaining}%"
    temp = "未知" if msg.temperature == 32767 else f"{msg.temperature / 100:.2f}°C"
    print(f"電池 {msg.id}：電量 {pct}，溫度 {temp}")
