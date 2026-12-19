import os, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

m = mavutil.mavlink_connection("udpout:127.0.0.1:14600", dialect="mydrone", source_system=1)
pct = 100
while True:
    m.mav.battery_mini_send(0, pct, 2534)  # id, remaining, temperature
    pct = max(pct - 1, 0)
    time.sleep(1)
