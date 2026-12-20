#!/usr/bin/env python3
"""Check the MCU component from the ground station side, through the autopilot.

The component is wired to the autopilot (PX4 TELEM port / ArduPilot SERIALn); this
script talks only to the autopilot's GCS link, so everything it sees has been
routed by the autopilot:

    python3 gcs_check.py udpin:0.0.0.0:14550     # PX4 SITL
    python3 gcs_check.py tcp:127.0.0.1:5760      # ArduPilot SITL
    python3 gcs_check.py --basic URL             # beginner/hello_component.c (no parameters)

Exit code 0 when every check passed.
"""
import os
import statistics
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
URL = ARGS[0] if ARGS else "udpin:0.0.0.0:14550"
BASIC = "--basic" in sys.argv
COMP = 25
M = mavutil.mavlink
conn = mavutil.mavlink_connection(URL, source_system=255, source_component=190)
T0 = time.monotonic()
next_hb = 0.0
failures = 0


def log(text):
    print(f"{time.monotonic() - T0:7.1f}s {text}", flush=True)


def check(ok, text):
    global failures
    failures += 0 if ok else 1
    log(("PASS " if ok else "FAIL ") + text)


def pump(seconds, want=None):
    """Read for `seconds`, keep our GCS heartbeat going, return matching messages."""
    global next_hb
    got = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if time.monotonic() >= next_hb:
            next_hb = time.monotonic() + 1
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        msg = conn.recv_match(blocking=True, timeout=0.05)
        if msg is None or msg.get_type() == "BAD_DATA":
            continue
        msg.t = time.monotonic()
        if want is None or want(msg):
            got.append(msg)
    return got


def wait_for(seconds, want):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        got = pump(0.05, want)
        if got:
            return got[0]
    return None


def from_comp(kind, comp=COMP):
    return lambda m: m.get_type() == kind and m.get_srcComponent() == comp


def command(target_comp, cmd, *p, use_int=False):
    p = list(p) + [0] * (7 - len(p))
    if use_int:
        conn.mav.command_int_send(target, target_comp, 0, cmd, 0, 0, p[0], p[1], p[2], p[3],
                                  int(p[4]), int(p[5]), p[6])
    else:
        conn.mav.command_long_send(target, target_comp, cmd, 0, *p)
    return time.monotonic()


def ack_from_comp(cmd, seconds=3):
    return wait_for(seconds, lambda m: m.get_type() == "COMMAND_ACK" and m.command == cmd
                    and m.get_srcComponent() == COMP)


def rate(kind, seconds=6, comp=COMP):
    return len(pump(seconds, from_comp(kind, comp))) / seconds


# 1. Autopilot and component appear on the GCS link
hb = wait_for(60, lambda m: m.get_type() == "HEARTBEAT" and m.get_srcComponent() == 1
              and m.autopilot != M.MAV_AUTOPILOT_INVALID)
check(hb is not None, f"autopilot heartbeat (system {hb.get_srcSystem() if hb else '-'})")
if hb is None:
    sys.exit(1)
target = hb.get_srcSystem()
chb = wait_for(30, from_comp("HEARTBEAT"))
check(chb is not None, "component heartbeat forwarded by the autopilot"
      + (f": {target}/{COMP}, type {chb.type}, autopilot {chb.autopilot}, "
         f"MAVLink {2 if chb.get_msgbuf()[0] == 0xFD else 1}" if chb else ""))
if chb is None:
    sys.exit(1)

# 2. Rates as seen by the GCS (the serial link and the forwarding sit in between)
command(1, M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 500000)  # autopilot's own copy
msgs = pump(8)
hb_rate = sum(1 for m in msgs if from_comp("HEARTBEAT")(m)) / 8
ds = [m for m in msgs if from_comp("DISTANCE_SENSOR")(m)]
check(0.8 <= hb_rate <= 1.2, f"component HEARTBEAT {hb_rate:.2f} Hz")
check(8 <= len(ds) / 8 <= 11, f"component DISTANCE_SENSOR {len(ds) / 8:.2f} Hz")
if ds:
    d = ds[-1]
    log(f"     last component reading: {d.current_distance} cm, max {d.max_distance}, orientation {d.orientation}")

# 3. Did the autopilot use the reading? Its own DISTANCE_SENSOR (component 1) should carry it.
ap_ds = [m for m in msgs if from_comp("DISTANCE_SENSOR", 1)(m)]
for m in ap_ds[-4:]:
    log(f"     autopilot DISTANCE_SENSOR id {m.id}: {m.current_distance} cm, max {m.max_distance}, "
        f"orientation {m.orientation}, type {m.type}")
used = False
for m in ap_ds:
    if m.max_distance == 400:                          # ours says 400 cm; SIH's own says 10000
        near = min(ds, key=lambda d: abs(d.t - m.t), default=None)
        if near is not None and abs(near.current_distance - m.current_distance) <= 15:
            used = True
check(used, "autopilot republishes our reading in its own DISTANCE_SENSOR")

# 4. Parameters
if BASIC:
    command(COMP, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_DISTANCE_SENSOR)
    a = ack_from_comp(M.MAV_CMD_REQUEST_MESSAGE)
    check(a is not None and a.result == 0, f"REQUEST_MESSAGE(DISTANCE_SENSOR) -> {a.result if a else None}")
    command(COMP, M.MAV_CMD_DO_SET_SERVO, 1, 1500)
    a = ack_from_comp(M.MAV_CMD_DO_SET_SERVO)
    check(a is not None and a.result == M.MAV_RESULT_UNSUPPORTED, f"DO_SET_SERVO -> {a.result if a else None} (UNSUPPORTED=3)")
    command(0, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_HEARTBEAT)
    acks = pump(3, lambda m: m.get_type() == "COMMAND_ACK" and m.command == M.MAV_CMD_REQUEST_MESSAGE)
    who = sorted((m.get_srcSystem(), m.get_srcComponent(), m.result) for m in acks)
    check(who and all(c != COMP for _, c, _ in who), f"broadcast REQUEST_MESSAGE answered by {who}")
    log(f"done, {failures} failure(s)")
    sys.exit(1 if failures else 0)

conn.mav.param_request_list_send(target, COMP)
pv = pump(4, from_comp("PARAM_VALUE"))
names = {m.param_id: m.param_value for m in pv}
check(len(names) == 3 and all(m.param_count == 3 for m in pv),
      f"PARAM_REQUEST_LIST -> {len(pv)} PARAM_VALUE: {names}")
conn.mav.param_set_send(target, COMP, b"RNG_RATE_HZ", 5, M.MAV_PARAM_TYPE_REAL32)
echo = wait_for(3, from_comp("PARAM_VALUE"))
check(echo is not None and echo.param_id == "RNG_RATE_HZ" and echo.param_value == 5,
      f"PARAM_SET RNG_RATE_HZ 5 -> echo {echo.param_value if echo else None}")
r = rate("DISTANCE_SENSOR")
check(4 <= r <= 6, f"DISTANCE_SENSOR now {r:.2f} Hz")
conn.mav.param_set_send(target, COMP, b"RNG_RATE_HZ", 500, M.MAV_PARAM_TYPE_REAL32)
echo = wait_for(3, from_comp("PARAM_VALUE"))
check(echo is not None and echo.param_value == 5, f"PARAM_SET 500 rejected -> echo {echo.param_value if echo else None}")
conn.mav.param_set_send(target, COMP, b"RNG_RATE_HZ", 10, M.MAV_PARAM_TYPE_REAL32)
wait_for(3, from_comp("PARAM_VALUE"))

# 5. Commands addressed to the component
command(COMP, M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 500000)
a = ack_from_comp(M.MAV_CMD_SET_MESSAGE_INTERVAL)
check(a is not None and a.result == 0, f"SET_MESSAGE_INTERVAL 500000 us -> ACK {a.result if a else None}")
r = rate("DISTANCE_SENSOR")
check(1.5 <= r <= 2.5, f"DISTANCE_SENSOR now {r:.2f} Hz")
command(COMP, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_DISTANCE_SENSOR)
mi = wait_for(3, from_comp("MESSAGE_INTERVAL"))
check(mi is not None and mi.interval_us == 500000, f"MESSAGE_INTERVAL -> {mi.interval_us if mi else None} us")
command(COMP, M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 0)
ack_from_comp(M.MAV_CMD_SET_MESSAGE_INTERVAL)

rtts = []
for i in range(5):
    t = command(COMP, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_HEARTBEAT)
    a = ack_from_comp(M.MAV_CMD_REQUEST_MESSAGE)
    if a is not None:
        rtts.append((a.t - t) * 1000)
    pump(0.3)
check(len(rtts) == 5, "REQUEST_MESSAGE(HEARTBEAT) x5 -> ACK every time"
      + (f", round trip median {statistics.median(rtts):.0f} ms (min {min(rtts):.0f}, max {max(rtts):.0f})" if rtts else ""))

command(COMP, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
a = ack_from_comp(M.MAV_CMD_REQUEST_MESSAGE)
check(a is not None and a.result == M.MAV_RESULT_DENIED, f"REQUEST_MESSAGE(GLOBAL_POSITION_INT) -> {a.result if a else None} (DENIED=2)")
command(COMP, M.MAV_CMD_DO_SET_SERVO, 1, 1500)
a = ack_from_comp(M.MAV_CMD_DO_SET_SERVO)
check(a is not None and a.result == M.MAV_RESULT_UNSUPPORTED, f"DO_SET_SERVO -> {a.result if a else None} (UNSUPPORTED=3)")
command(COMP, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_DISTANCE_SENSOR, use_int=True)
a = ack_from_comp(M.MAV_CMD_REQUEST_MESSAGE)
check(a is not None and a.result == 0, f"COMMAND_INT REQUEST_MESSAGE(DISTANCE_SENSOR) -> {a.result if a else None}")

# 6. A broadcast command: only the autopilot should answer
command(0, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_HEARTBEAT)
acks = pump(3, lambda m: m.get_type() == "COMMAND_ACK" and m.command == M.MAV_CMD_REQUEST_MESSAGE)
who = sorted((m.get_srcSystem(), m.get_srcComponent(), m.result) for m in acks)
check(who and all(c != COMP for _, c, _ in who), f"broadcast REQUEST_MESSAGE answered by {who}")

log(f"done, {failures} failure(s)")
sys.exit(1 if failures else 0)
