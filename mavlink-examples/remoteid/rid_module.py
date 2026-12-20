#!/usr/bin/env python3
"""A simulated Remote ID (Open Drone ID) transmitter on a flight controller's serial port.

It behaves like a MAVLink RID module such as ArduRemoteID, except that the
"radio" is the terminal: what it would broadcast is encoded with
odid_encode.py and printed.

    python3 rid_module.py /dev/ttyUSB0,57600
    python3 rid_module.py /tmp/ttyMCU,57600 --hb-status 0      # heartbeat like ArduRemoteID (MAV_STATE_UNINIT)
    python3 rid_module.py /tmp/ttyMCU,57600 --request-basic-id # ask PX4 to stream OPEN_DRONE_ID_BASIC_ID

What it does:
  * learns the vehicle's system ID from the first non-GCS HEARTBEAT, sends nothing before;
  * sends HEARTBEAT (type MAV_TYPE_ODID, compid MAV_COMP_ID_ODID_TXRX_1) and
    OPEN_DRONE_ID_ARM_STATUS once a second;
  * keeps the newest BASIC_ID / LOCATION / SELF_ID / SYSTEM / OPERATOR_ID it receives,
    ignoring messages from other RID components (compid 236-238) and messages whose
    target is not 0 or itself;
  * decides GOOD_TO_ARM with the same rules as ArduRemoteID (transport.cpp);
  * prints a SUMMARY line (JSON) at exit: counts, rates and senders per message.
"""
import argparse
import json
import os
import signal
import statistics
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

import odid_encode  # noqa: E402

M = mavutil.mavlink
ODID_COMPS = (M.MAV_COMP_ID_ODID_TXRX_1, M.MAV_COMP_ID_ODID_TXRX_2, M.MAV_COMP_ID_ODID_TXRX_3)
ODID_IDS = {M.MAVLINK_MSG_ID_OPEN_DRONE_ID_BASIC_ID, M.MAVLINK_MSG_ID_OPEN_DRONE_ID_LOCATION,
            M.MAVLINK_MSG_ID_OPEN_DRONE_ID_AUTHENTICATION, M.MAVLINK_MSG_ID_OPEN_DRONE_ID_SELF_ID,
            M.MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM, M.MAVLINK_MSG_ID_OPEN_DRONE_ID_OPERATOR_ID,
            M.MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM_UPDATE, M.MAVLINK_MSG_ID_OPEN_DRONE_ID_MESSAGE_PACK}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("url", help="serial device[,baud] or any pymavlink URL")
ap.add_argument("--compid", type=int, default=M.MAV_COMP_ID_ODID_TXRX_1)
ap.add_argument("--sysid", type=int, default=0, help="fixed system ID (default: learn from the autopilot)")
ap.add_argument("--hb-status", type=int, default=M.MAV_STATE_STANDBY, help="HEARTBEAT.system_status (default 3 STANDBY)")
ap.add_argument("--request-basic-id", action="store_true", help="send MAV_CMD_SET_MESSAGE_INTERVAL for OPEN_DRONE_ID_BASIC_ID")
ap.add_argument("--strict", action="store_true",
                help="also treat an empty OPERATOR_ID / SELF_ID text as missing (ArduRemoteID only checks arrival)")
ap.add_argument("--no-target-filter", action="store_true",
                help="accept OPEN_DRONE_ID_* whatever their target (ArduRemoteID does not check target fields)")
ap.add_argument("--force-good", action="store_true", help="always report GOOD_TO_ARM")
ap.add_argument("--duration", type=float, default=0, help="stop after this many seconds")
ap.add_argument("--quiet", action="store_true", help="no AIR lines")
args = ap.parse_args()

conn = mavutil.mavlink_connection(args.url, source_system=args.sysid or 1, source_component=args.compid,
                                  autoreconnect=True)
T0 = time.monotonic()
sysid = args.sysid          # 0 until learned
gcs_sysids = set()
latest = {}                 # message name -> newest message accepted
last_rx = {}                # message name -> monotonic time accepted
last_system_ts = None
stats = {}                  # (name, sysid, compid) -> list of receive times
not_for_me = {}             # name -> count (target was someone else)
ignored_rid = 0             # messages from other RID components
arm_state = None
next_1hz = 0.0
next_air = 0.0
next_req = 0.0
basic_id_acked = None


def log(text):
    print(f"{time.monotonic() - T0:7.1f}s {text}", flush=True)


def have_basic_id():
    b = latest.get("OPEN_DRONE_ID_BASIC_ID")
    return b is not None and 0 < b.id_type <= M.MAV_ODID_ID_TYPE_SPECIFIC_SESSION_ID and bytes(b.uas_id).strip(b"\0")


def empty_text(name, field):
    m = latest.get(name)
    v = getattr(m, field, "") if m else ""
    return not (v if isinstance(v, str) else bytes(v).decode("latin-1")).strip("\0 ")


def arm_check(now):
    """ArduRemoteID Transport::arm_status_check(), same order and words."""
    if args.force_good:
        return M.MAV_ODID_ARM_STATUS_GOOD_TO_ARM, ""

    def stale(name, max_age):
        return name not in last_rx or now - last_rx[name] > max_age

    ret = ""
    ret += "LOC " if stale("OPEN_DRONE_ID_LOCATION", 3.0) else ""
    ret += "" if have_basic_id() else "ID "
    ret += "SELF_ID " if stale("OPEN_DRONE_ID_SELF_ID", 22.0) or (args.strict and empty_text("OPEN_DRONE_ID_SELF_ID", "description")) else ""
    ret += "OP_ID " if stale("OPEN_DRONE_ID_OPERATOR_ID", 22.0) or (args.strict and empty_text("OPEN_DRONE_ID_OPERATOR_ID", "operator_id")) else ""
    ret += "SYS " if stale("OPEN_DRONE_ID_SYSTEM", 3.0) else ""
    loc = latest.get("OPEN_DRONE_ID_LOCATION")
    ret += "LOC " if loc is None or (loc.latitude == 0 and loc.longitude == 0) else ""
    sysm = latest.get("OPEN_DRONE_ID_SYSTEM")
    ret += "OP_LOC " if sysm is None or (sysm.operator_latitude == 0 and sysm.operator_longitude == 0) else ""
    return (M.MAV_ODID_ARM_STATUS_GOOD_TO_ARM if not ret else M.MAV_ODID_ARM_STATUS_PRE_ARM_FAIL_GENERIC), ret


def for_me(msg):
    ts, tc = getattr(msg, "target_system", 0), getattr(msg, "target_component", 0)
    return ts in (0, sysid) and tc in (0, args.compid)


def handle(msg, now):
    global sysid, ignored_rid, last_system_ts, basic_id_acked
    name, src_sys, src_comp = msg.get_type(), msg.get_srcSystem(), msg.get_srcComponent()
    if name == "HEARTBEAT":
        if msg.type == M.MAV_TYPE_GCS:
            if src_sys not in gcs_sysids:
                gcs_sysids.add(src_sys)
                log(f"GCS seen: sysid {src_sys}")
        elif sysid == 0 and src_sys > 0 and msg.type != M.MAV_TYPE_ODID:
            sysid = src_sys
            conn.mav.srcSystem = sysid
            log(f"learned system ID {sysid} from HEARTBEAT of {src_sys}/{src_comp} (type {msg.type})")
        return
    if name == "COMMAND_ACK" and msg.command == M.MAV_CMD_SET_MESSAGE_INTERVAL:
        if basic_id_acked is None:
            log(f"SET_MESSAGE_INTERVAL(BASIC_ID) ack result {msg.result}")
        basic_id_acked = msg.result
        return
    if msg.get_msgId() not in ODID_IDS:
        return
    if src_comp in ODID_COMPS:          # another UA's data relayed by a RID receiver
        ignored_rid += 1
        return
    if not for_me(msg):
        key = f"{name.replace('OPEN_DRONE_ID_', '')} from {src_sys}/{src_comp} to {msg.target_system}/{msg.target_component}"
        not_for_me[key] = not_for_me.get(key, 0) + 1
        if not args.no_target_filter:
            return
    stats.setdefault((name, src_sys, src_comp), []).append(now)
    if name == "OPEN_DRONE_ID_SYSTEM_UPDATE":
        # merge into SYSTEM like ArduRemoteID: only counts once a full SYSTEM arrived
        s = latest.get("OPEN_DRONE_ID_SYSTEM")
        if s is not None:
            for f in ("operator_latitude", "operator_longitude", "operator_altitude_geo", "timestamp"):
                setattr(s, f, getattr(msg, f))
            last_rx["OPEN_DRONE_ID_SYSTEM"] = now
        return
    if name == "OPEN_DRONE_ID_BASIC_ID" and not (bytes(msg.uas_id).strip(b"\0") and 0 < msg.id_type <= 4):
        return                          # keep the old one, like ArduRemoteID
    latest[name] = msg
    last_rx[name] = now


def send_1hz(now):
    global arm_state
    conn.mav.heartbeat_send(M.MAV_TYPE_ODID, M.MAV_AUTOPILOT_INVALID, 0, 0, args.hb_status)
    status, reason = arm_check(now)
    conn.mav.open_drone_id_arm_status_send(status, reason.encode()[:50])
    if (status, reason) != arm_state:
        arm_state = (status, reason)
        log("ARM_STATUS " + ("GOOD_TO_ARM" if status == 0 else f"PRE_ARM_FAIL '{reason.strip()}'"))


def air(now):
    """What a transmitter would put on the air this second (Bluetooth 5 / Wi-Fi: one message pack)."""
    encoded = []
    for name, enc in odid_encode.ENCODERS.items():
        msg = latest.get(name)
        if msg is None:
            continue
        try:
            encoded.append(enc(msg))
        except ValueError as e:
            log(f"AIR cannot encode {name}: {e}")
    if not encoded:
        return
    pack = odid_encode.message_pack(encoded)
    if not args.quiet:
        log(f"AIR pack {len(pack)} bytes, {len(encoded)} messages:")
        for raw in encoded:
            print(f"           {raw.hex()}  {odid_encode.describe(raw)}", flush=True)


def summary():
    out = {"sysid": sysid, "gcs_sysids": sorted(gcs_sysids), "ignored_rid": ignored_rid,
           "not_for_me": not_for_me, "arm_status": arm_state and {"status": arm_state[0], "reason": arm_state[1].strip()},
           "basic_id_ack": basic_id_acked, "messages": {}}
    for (name, s, c), times in sorted(stats.items()):
        gaps = [b - a for a, b in zip(times, times[1:])]
        out["messages"].setdefault(name.replace("OPEN_DRONE_ID_", ""), []).append({
            "from": f"{s}/{c}", "count": len(times),
            "rate_hz": round((len(times) - 1) / (times[-1] - times[0]), 2) if len(times) > 1 else 0,
            "gap_median_s": round(statistics.median(gaps), 2) if gaps else None,
            "gap_max_s": round(max(gaps), 2) if gaps else None})
    loc = latest.get("OPEN_DRONE_ID_LOCATION")
    if loc:
        out["last_location"] = {k: getattr(loc, k) for k in ("status", "latitude", "longitude", "altitude_geodetic",
                                                            "height", "height_reference", "timestamp", "speed_horizontal")}
    out["location_status_seen"] = location_status_seen
    out["max_height"] = max_height
    out["loc_ts_offset_s"] = round(statistics.median(ts_offsets), 2) if ts_offsets else None
    b = latest.get("OPEN_DRONE_ID_BASIC_ID")
    if b:
        out["basic_id"] = {"id_type": b.id_type, "ua_type": b.ua_type,
                           "uas_id": bytes(b.uas_id).rstrip(b"\0").decode("latin-1"),
                           "from": f"{b.get_srcSystem()}/{b.get_srcComponent()}"}
    for key, name, field in (("operator_id", "OPEN_DRONE_ID_OPERATOR_ID", "operator_id"),
                             ("self_id", "OPEN_DRONE_ID_SELF_ID", "description")):
        m = latest.get(name)
        if m:
            v = getattr(m, field)
            out[key] = (v if isinstance(v, str) else bytes(v).decode("latin-1")).rstrip("\0")
    s = latest.get("OPEN_DRONE_ID_SYSTEM")
    if s:
        out["system"] = {"from": f"{s.get_srcSystem()}/{s.get_srcComponent()}",
                         "operator_location_type": s.operator_location_type,
                         "operator_latitude": s.operator_latitude, "operator_longitude": s.operator_longitude}
    print("SUMMARY " + json.dumps(out, sort_keys=True), flush=True)


location_status_seen = []
max_height = None
ts_offsets = []
running = True


def stop(*_):
    global running
    running = False


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
log(f"RID module compid {args.compid}, heartbeat system_status {args.hb_status}, waiting for the autopilot")

while running and not (args.duration and time.monotonic() - T0 > args.duration):
    now = time.monotonic()
    if sysid and now >= next_1hz:
        next_1hz = now + 1.0
        send_1hz(now)
    if sysid and args.request_basic_id and now >= next_req and basic_id_acked != 0:
        next_req = now + 2.0
        conn.mav.command_long_send(sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                   M.MAVLINK_MSG_ID_OPEN_DRONE_ID_BASIC_ID, 1e6, 0, 0, 0, 0, 0)
    if sysid and now >= next_air:
        next_air = now + 5.0
        air(now)
    msg = conn.recv_match(blocking=True, timeout=0.05)
    if msg is None or msg.get_type() == "BAD_DATA":
        continue
    handle(msg, time.monotonic())
    if msg.get_type() == "OPEN_DRONE_ID_LOCATION" and msg.get_srcComponent() not in ODID_COMPS and for_me(msg):
        if not location_status_seen or location_status_seen[-1] != msg.status:
            location_status_seen.append(msg.status)
            log(f"LOCATION status -> {msg.status} (0 undeclared, 1 ground, 2 airborne, 3 emergency, 4 RID failure)")
        if msg.height != -1000:
            max_height = msg.height if max_height is None else max(max_height, msg.height)
        if msg.timestamp != 0xFFFF:   # seconds after the UTC hour vs this computer's UTC clock
            ts_offsets.append((msg.timestamp - time.time() % 3600 + 1800) % 3600 - 1800)

summary()
