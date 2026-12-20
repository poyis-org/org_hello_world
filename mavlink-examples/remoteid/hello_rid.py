#!/usr/bin/env python3
"""The smallest Remote ID module: say "I'm here and ready", print what the autopilot sends.

    python3 hello_rid.py /dev/ttyUSB0,57600      # a serial port wired to the autopilot's TELEM2 / SERIAL2

1. Wait for the autopilot's HEARTBEAT and take its system ID: the module is part of that vehicle.
2. Once a second send HEARTBEAT (type MAV_TYPE_ODID, component MAV_COMP_ID_ODID_TXRX_1 = 236)
   and OPEN_DRONE_ID_ARM_STATUS (always "good to arm" here; a real module checks its data first).
3. Print every OPEN_DRONE_ID_* message that arrives, with who sent it.
"""
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
url = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0,57600"
conn = mavutil.mavlink_connection(url, source_component=M.MAV_COMP_ID_ODID_TXRX_1)

while True:                                      # step 1: skip ground stations, they forward too
    hb = conn.recv_match(type="HEARTBEAT", blocking=True)
    if hb.type not in (M.MAV_TYPE_GCS, M.MAV_TYPE_ODID):
        break
conn.mav.srcSystem = hb.get_srcSystem()
print(f"autopilot is system {conn.mav.srcSystem}, joining it as component 236", flush=True)

next_send = 0.0
while True:
    if time.monotonic() >= next_send:            # step 2
        next_send = time.monotonic() + 1
        conn.mav.heartbeat_send(M.MAV_TYPE_ODID, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_STANDBY)
        conn.mav.open_drone_id_arm_status_send(M.MAV_ODID_ARM_STATUS_GOOD_TO_ARM, bytes(50))
    msg = conn.recv_match(blocking=True, timeout=0.1)
    if msg is None or not msg.get_type().startswith("OPEN_DRONE_ID_"):
        continue
    who = f"{msg.get_srcSystem()}/{msg.get_srcComponent()}"
    kind = msg.get_type()[len("OPEN_DRONE_ID_"):]   # step 3
    if kind == "LOCATION":
        print(f"{who} LOCATION status={msg.status} lat={msg.latitude / 1e7:.6f} lon={msg.longitude / 1e7:.6f} "
              f"alt={msg.altitude_geodetic:.1f} m height={msg.height:.1f} m", flush=True)
    elif kind == "BASIC_ID":
        print(f"{who} BASIC_ID id_type={msg.id_type} ua_type={msg.ua_type} "
              f"uas_id={bytes(msg.uas_id).rstrip(bytes(1)).decode(errors='replace')}", flush=True)
    elif kind == "SYSTEM":
        print(f"{who} SYSTEM operator at {msg.operator_latitude / 1e7:.6f}, {msg.operator_longitude / 1e7:.6f} "
              f"(location type {msg.operator_location_type})", flush=True)
    else:
        print(f"{who} {kind}", flush=True)
