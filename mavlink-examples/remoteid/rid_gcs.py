#!/usr/bin/env python3
"""Ground station side of Remote ID: send the operator data the way QGroundControl
does, watch what the RID module reports, and try to arm.

    python3 rid_gcs.py udpin:0.0.0.0:14550 --send qgc --steps wait:20,arm,disarm      # PX4 SITL
    python3 rid_gcs.py tcp:127.0.0.1:5760  --send qgc --steps wait:20,arm,disarm      # ArduPilot SITL

--send qgc        like QGC v5.1.5 RemoteIDManager: only after an OPEN_DRONE_ID_ARM_STATUS
                  from a RID component arrives, send SYSTEM, BASIC_ID, SELF_ID and
                  OPERATOR_ID at 1 Hz, addressed to the autopilot (vehicle sysid, compid 1)
--send broadcast  the same messages with target 0/0 (what the MAVLink spec recommends)
--send none       send nothing (default)

--steps is a comma separated list run in order:
  wait:N        keep listening N seconds        arm / forcearm / disarm
  basic:on|off  start/stop sending BASIC_ID     send:on|off   start/stop all RID sending
  opid:on|off   start/stop sending OPERATOR_ID  mode:qgc|broadcast  change --send
  fakearm:on    also send an ARM_STATUS GOOD_TO_ARM from this GCS (spoofing test)
  fly:ALT       take off (GUIDED on ArduPilot), climb, hover 10 s, land, wait for disarm
  mark:TEXT     print a marker line

Every outcome is printed as a "RESULT key=value" line; STATUSTEXT goes to "TEXT" lines.
"""
import argparse
import math
import os
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
ODID_COMPS = (M.MAV_COMP_ID_ODID_TXRX_1, M.MAV_COMP_ID_ODID_TXRX_2, M.MAV_COMP_ID_ODID_TXRX_3)

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("url")
ap.add_argument("--send", choices=("qgc", "broadcast", "none"), default="none")
ap.add_argument("--steps", default="wait:30")
ap.add_argument("--operator-id", default="FIN87astrdge12k8")
ap.add_argument("--uas-id", default="1596A1234567890ABCDE", help="CTA-2063-A style serial for BASIC_ID")
ap.add_argument("--self-id", default="Survey flight")
ap.add_argument("--op-lat", type=float, default=-35.3632, help="operator latitude (FIXED location)")
ap.add_argument("--op-lon", type=float, default=149.1652)
ap.add_argument("--op-alt", type=float, default=584.0)
args = ap.parse_args()

conn = mavutil.mavlink_connection(args.url, source_system=255, source_component=190)
T0 = time.monotonic()
vehicle = None                    # (sysid, compid, autopilot) of the flight controller
rid_seen = {}                     # "sysid/compid" -> {"hb_status":..., "arm_status":..., "error":...}
sending = args.send != "none"
send_basic = True
send_opid = True
fake_arm = False
next_hb = next_send = 0.0
odid_at_gcs = {}                  # ODID messages that reached the GCS: name -> {"from": set, "count": n}
arm_count = 0
last_arm_status_rx = None
vehicle_armed = False
systime_offsets = []             # autopilot UTC (SYSTEM_TIME) minus this computer's clock


def log(text):
    print(f"{time.monotonic() - T0:7.1f}s {text}", flush=True)


def result(key, value):
    log(f"RESULT {key}={value}")


def target():
    if args.send == "broadcast":
        return 0, 0
    return vehicle[0], vehicle[1]     # QGC: _targetSystem/_targetComponent = vehicle id / compId


def fixed(text, size):
    return text.encode()[:size].ljust(size, b"\0")


def send_rid():
    """One round of RemoteIDManager::_sendMessages(): SYSTEM always, then the optional ones."""
    ts, tc = target()
    unknown = bytes(20)
    secs_2019 = int(time.time()) - 1546300800
    conn.mav.open_drone_id_system_send(ts, tc, unknown, M.MAV_ODID_OPERATOR_LOCATION_TYPE_FIXED,
                                       M.MAV_ODID_CLASSIFICATION_TYPE_UNDECLARED,
                                       int(args.op_lat * 1e7), int(args.op_lon * 1e7), 1, 0, -1000.0, -1000.0,
                                       M.MAV_ODID_CATEGORY_EU_UNDECLARED, M.MAV_ODID_CLASS_EU_UNDECLARED,
                                       args.op_alt, secs_2019)
    if send_basic:
        conn.mav.open_drone_id_basic_id_send(ts, tc, unknown, M.MAV_ODID_ID_TYPE_SERIAL_NUMBER,
                                             M.MAV_ODID_UA_TYPE_HELICOPTER_OR_MULTIROTOR, fixed(args.uas_id, 20))
    conn.mav.open_drone_id_self_id_send(ts, tc, unknown, M.MAV_ODID_DESC_TYPE_TEXT, fixed(args.self_id, 23))
    if send_opid:
        conn.mav.open_drone_id_operator_id_send(ts, tc, unknown, M.MAV_ODID_OPERATOR_ID_TYPE_CAA,
                                                fixed(args.operator_id, 20))


def handle(msg):
    global vehicle, last_arm_status_rx, vehicle_armed
    name, s, c = msg.get_type(), msg.get_srcSystem(), msg.get_srcComponent()
    if name == "COMMAND_ACK":
        ack_box[msg.command] = ACK_NAMES.get(msg.result, str(msg.result))
    if name == "HEARTBEAT":
        if vehicle and (s, c) == vehicle[:2]:
            vehicle_armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        if msg.type == M.MAV_TYPE_ODID:
            entry = rid_seen.setdefault(f"{s}/{c}", {})
            if entry.get("hb_status") != msg.system_status:
                log(f"RID module {s}/{c} HEARTBEAT system_status {msg.system_status}")
            entry["hb_status"] = msg.system_status
        elif vehicle is None and msg.autopilot != M.MAV_AUTOPILOT_INVALID and msg.type != M.MAV_TYPE_GCS:
            vehicle = (s, c, msg.autopilot)
            log(f"vehicle {s}/{c} autopilot {'PX4' if msg.autopilot == M.MAV_AUTOPILOT_PX4 else 'ArduPilot'}")
    elif name == "SYSTEM_TIME" and msg.time_unix_usec:
        systime_offsets.append(msg.time_unix_usec / 1e6 - time.time())
    elif name == "STATUSTEXT":
        log(f"TEXT [{msg.severity}] {msg.text}")
    elif name == "OPEN_DRONE_ID_ARM_STATUS":
        err = msg.error.rstrip("\0") if isinstance(msg.error, str) else bytes(msg.error).rstrip(b"\0").decode()
        # QGC accepts ARM_STATUS from compid 236-238, or from the autopilot compid (ArduPilot + CAN module)
        if (c in ODID_COMPS or c == M.MAV_COMP_ID_AUTOPILOT1) and vehicle and s == vehicle[0]:
            last_arm_status_rx = time.monotonic()
        entry = rid_seen.setdefault(f"{s}/{c}", {})
        if (entry.get("arm_status"), entry.get("error")) != (msg.status, err):
            log(f"ARM_STATUS from {s}/{c}: {'GOOD_TO_ARM' if msg.status == 0 else 'FAIL'} '{err}'")
        entry["arm_status"], entry["error"] = msg.status, err
    if name.startswith("OPEN_DRONE_ID_"):
        e = odid_at_gcs.setdefault(name.replace("OPEN_DRONE_ID_", ""), {"from": set(), "count": 0})
        e["from"].add(f"{s}/{c}")
        e["count"] += 1


def pump(seconds):
    global next_hb, next_send
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        now = time.monotonic()
        if now >= next_hb:
            next_hb = now + 1
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
        if now >= next_send and vehicle:
            next_send = now + 1
            # QGC starts after the first ARM_STATUS and stops 2.5 s after the last one
            qgc_ok = args.send != "qgc" or (last_arm_status_rx and now - last_arm_status_rx < 2.5)
            if sending and qgc_ok:
                send_rid()
            if fake_arm:
                conn.mav.open_drone_id_arm_status_send(M.MAV_ODID_ARM_STATUS_GOOD_TO_ARM, bytes(50))
        msg = conn.recv_match(blocking=True, timeout=0.05)
        if msg is not None and msg.get_type() != "BAD_DATA":
            handle(msg)


ACK_NAMES = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED", 3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS"}
ack_box = {}


def command(cmd, *params, timeout=5.0):
    p = list(params) + [0] * (7 - len(params))
    ack_box.pop(cmd, None)
    conn.mav.command_long_send(vehicle[0], vehicle[1], cmd, 0, *p)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        pump(0.05)
        if cmd in ack_box:
            return ack_box.pop(cmd)
    return "TIMEOUT"


def armed():
    pump(1.0)
    return vehicle_armed


def fly(alt):
    if vehicle[2] == M.MAV_AUTOPILOT_ARDUPILOTMEGA:
        result("mode_guided", command(M.MAV_CMD_DO_SET_MODE, 1, 4))
    result("fly_arm", command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1))
    pump(1)
    if vehicle[2] == M.MAV_AUTOPILOT_ARDUPILOTMEGA:
        result("takeoff", command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt))
    else:   # PX4: NaN keeps the current position, altitude from MIS_TAKEOFF_ALT
        result("takeoff", command(M.MAV_CMD_NAV_TAKEOFF, -1, 0, 0, math.nan, math.nan, math.nan, math.nan))
    top = 0.0
    end = time.monotonic() + 30
    while time.monotonic() < end:
        pump(0.5)
        gp = conn.messages.get("GLOBAL_POSITION_INT")
        if gp:
            top = max(top, gp.relative_alt / 1000)
    result("max_rel_alt_m", round(top, 1))
    result("land", command(M.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, math.nan))
    end = time.monotonic() + 60
    while time.monotonic() < end and armed():
        pass
    result("disarmed_after_land", not armed())


log(f"GCS on {args.url}, sending: {args.send}")
end = time.monotonic() + 30
while vehicle is None and time.monotonic() < end:
    pump(0.2)
if vehicle is None:
    result("vehicle", "NONE")
    raise SystemExit(2)
if vehicle[2] == M.MAV_AUTOPILOT_ARDUPILOTMEGA:
    # ArduPilot streams nothing to a GCS until asked; GLOBAL_POSITION_INT is enough here
    conn.mav.request_data_stream_send(vehicle[0], vehicle[1], M.MAV_DATA_STREAM_POSITION, 2, 1)

command(M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_SYSTEM_TIME, 1e6, timeout=2)

for step in args.steps.split(","):
    key, _, val = step.partition(":")
    if key == "wait":
        pump(float(val))
    elif key in ("arm", "forcearm"):
        arm_count += 1
        res = command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196 if key == "forcearm" else 0)
        pump(1.5)
        result(f"{key}{arm_count}", res)
    elif key == "disarm":
        result("disarm", command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196))
    elif key == "basic":
        send_basic = val == "on"
    elif key == "send":
        sending = val == "on"
    elif key == "opid":
        send_opid = val == "on"
    elif key == "mode":
        args.send, sending = val, True
        log(f"now sending: {val}")
    elif key == "fakearm":
        fake_arm = val == "on"
    elif key == "fly":
        fly(float(val))
    elif key == "mark":
        log(f"MARK {val}")

if systime_offsets:
    systime_offsets.sort()
    result("systime_offset_s", round(systime_offsets[len(systime_offsets) // 2], 2))
for rid, info in rid_seen.items():
    result(f"rid_{rid.replace('/', '_')}", info)
result("odid_at_gcs", {k: {"from": sorted(v["from"]), "count": v["count"]} for k, v in sorted(odid_at_gcs.items())})
