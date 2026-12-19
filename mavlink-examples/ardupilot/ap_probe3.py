#!/usr/bin/env python3
"""Third ArduCopter SITL probe. Keeps every received message (Link.history), so replies that
arrive before a COMMAND_ACK are not lost. Same SITL setup as ap_probe2.py. Prints "RESULT " lines."""
import math
import os
import time

os.environ["MAVLINK20"] = "1"
os.environ["MAVLINK_DIALECT"] = "all"
from pymavlink import mavutil  # noqa: E402

from ap_probe import Link, connect, res_name, result  # noqa: E402

M = mavutil.mavlink


def pitch_of(q):
    return math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q[0] * q[2] - q[3] * q[1])))))


def params(link, label, seconds):
    m = link.m
    t0 = time.time()
    m.mav.param_request_list_send(m.target_system, m.target_component)
    total, last = None, time.time()
    while time.time() - t0 < seconds and time.time() - last < 10:
        if link.wait({"PARAM_VALUE"}, 1):
            last = time.time()
        got = link.since(t0, {"PARAM_VALUE"}, lambda p: p.param_index < 65535)
        if got:
            total = got[-1].param_count
            if len({p.param_index for p in got}) >= total:
                break
    got = link.since(t0, {"PARAM_VALUE"}, lambda p: p.param_index < 65535)
    n = len({p.param_index for p in got})
    span = (got[-1]._timestamp - got[0]._timestamp) if len(got) > 1 else 0
    result(label, f"{n}/{total} distinct params; first-to-last {span:.1f} s; waited {time.time() - t0:.1f} s")


def main():
    link = Link(connect("tcp:127.0.0.1:5760"))
    m = link.m
    m.target_component = 1
    link.pump(2)

    # 1. PARAM_REQUEST_LIST with Copter default stream rates (all 0), then with PARAM_VALUE interval set
    params(link, "PARAM_REQUEST_LIST, no streams requested", 40)
    r = link.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_PARAM_VALUE, 20000, 0, 0, 0, 0, 0))
    result("SET_MESSAGE_INTERVAL PARAM_VALUE 50 Hz", res_name(r))
    params(link, "PARAM_REQUEST_LIST after PARAM_VALUE interval set", 120)
    pv = link.set_param("MAV1_PARAMS", 0)
    result("param MAV1_PARAMS now", None if pv is None else pv.param_value)

    # 2. AVAILABLE_MODES
    t0 = time.time()
    r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AVAILABLE_MODES, 0, 0, 0, 0, 0, 0))
    link.pump(5)
    modes = link.since(t0, {"AVAILABLE_MODES"})
    result("AVAILABLE_MODES (PARAMS stream 0)", f"{res_name(r)}; {len(modes)} msgs: " + ", ".join(
        f"{x.custom_mode}={x.mode_name}/std{x.standard_mode}" for x in modes[:30]))
    link.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_AVAILABLE_MODES, 50000, 0, 0, 0, 0, 0))
    t0 = time.time()
    r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AVAILABLE_MODES, 0, 0, 0, 0, 0, 0))
    link.pump(5)
    modes = link.since(t0, {"AVAILABLE_MODES"})
    seen = {}
    for x in modes:
        seen[x.mode_index] = x
    result("AVAILABLE_MODES (interval 50 ms)", f"{res_name(r)}; {len(modes)} msgs, {len(seen)} distinct; " + ", ".join(
        f"{x.custom_mode}={x.mode_name}/std{x.standard_mode}/prop{x.properties}" for _, x in sorted(seen.items())))

    # 3. camera (servo camera, CAM1_TYPE=1)
    for mid, name in ((M.MAVLINK_MSG_ID_CAMERA_INFORMATION, "CAMERA_INFORMATION"),
                      (M.MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION, "GIMBAL_MANAGER_INFORMATION"),
                      (M.MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS, "GIMBAL_MANAGER_STATUS")):
        t0 = time.time()
        r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (mid, 0, 0, 0, 0, 0, 0))
        link.pump(2)
        got = link.since(t0, {name})
        result(f"REQUEST_MESSAGE {name}", f"{res_name(r)}; {got[0] if got else None}")
    for cmd, p, label in ((M.MAV_CMD_IMAGE_START_CAPTURE, (0, 0, 1, 0, 0, 0, 0), "IMAGE_START_CAPTURE single"),
                          (M.MAV_CMD_DO_DIGICAM_CONTROL, (0, 0, 0, 0, 1, 0, 0), "DO_DIGICAM_CONTROL shoot")):
        t0 = time.time()
        r = link.command(cmd, p)
        link.pump(3)
        got = link.since(t0, {"CAMERA_FEEDBACK", "CAMERA_IMAGE_CAPTURED", "CAMERA_TRIGGER"})
        result(label, f"{res_name(r)}; {[g.get_type() for g in got]}; first={got[0] if got else None}")

    # 4. gimbal (servo mount, MNT1_TYPE=1)
    link.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS, 200000, 0, 0, 0, 0, 0))
    t0 = time.time()
    r1 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, (-2, -2, -1, -1, 0, 0, 0))
    link.pump(2)
    st = link.since(t0, {"GIMBAL_MANAGER_STATUS"})
    result("DO_GIMBAL_MANAGER_CONFIGURE -2 (us = 255/190)", f"{res_name(r1)}; status={st[-1] if st else None}")
    r2 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, (-45, 0, math.nan, math.nan, 0, 0, 0))
    t0 = time.time()
    link.pump(4)
    att = link.since(t0, {"GIMBAL_DEVICE_ATTITUDE_STATUS"})
    result("PITCHYAW -45 from owner", f"{res_name(r2)}; pitch now {pitch_of(att[-1].q):.1f} deg" if att else f"{res_name(r2)}; no attitude")
    other = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=77, source_component=191)
    other.wait_heartbeat(timeout=10)
    t_hb = time.time()
    for _ in range(4):
        other.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        link.pump(0.5)
    fwd = link.since(t_hb, {"HEARTBEAT"}, lambda h: h.get_srcSystem() == 77)
    result("routing: HB from sysid 77 on 5762 seen on 5760", f"{len(fwd)} heartbeats")
    other.mav.command_long_send(1, 1, M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 0, -10, 0, math.nan, math.nan, 0, 0, 0)
    ack = other.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    t0 = time.time()
    link.pump(4)
    att = link.since(t0, {"GIMBAL_DEVICE_ATTITUDE_STATUS"})
    result("PITCHYAW -10 from non-owner sysid 77", f"ack={None if ack is None else res_name(ack.result)}; "
           f"pitch now {pitch_of(att[-1].q):.1f} deg" if att else "no attitude")
    t0 = time.time()
    r3 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, (-3, -3, -1, -1, 0, 0, 0))
    link.pump(2)
    st = link.since(t0, {"GIMBAL_MANAGER_STATUS"})
    result("DO_GIMBAL_MANAGER_CONFIGURE -3 (release)", f"{res_name(r3)}; status={st[-1] if st else None}")


if __name__ == "__main__":
    main()
