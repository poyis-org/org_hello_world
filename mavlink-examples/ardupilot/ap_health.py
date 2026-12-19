#!/usr/bin/env python3
"""CI probe: estimator/sensor health on ArduCopter SITL, with injected faults.

Phases: baseline -> GPS disabled on the ground (PreArm text, arming) -> hover in GUIDED ->
accel noise (VIBRATION) -> GPS disabled in the air (EKF failsafe). Uses ../heartbeat/healthlib.py.
"""
import sys
import time

from pymavlink import mavutil

import healthlib

URL = sys.argv[1] if len(sys.argv) > 1 else "tcp:127.0.0.1:5760"
M = mavutil.mavlink
MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
STREAMS = {"SYS_STATUS": 1, "GPS_RAW_INT": 24, "EKF_STATUS_REPORT": 193, "VIBRATION": 241,
           "GLOBAL_POSITION_INT": 33}
T0 = time.monotonic()
conn = mavutil.mavlink_connection(URL, source_system=255, source_component=190)
last = {}
state = {"mode": None, "armed": None, "sysstat": None}
shown = set()


def log(kind, text):
    print(f"{time.monotonic() - T0:7.1f}s [{kind}] {text}", flush=True)


def pump(seconds):
    end = time.monotonic() + seconds
    next_hb = 0
    while time.monotonic() < end:
        if time.monotonic() >= next_hb:
            next_hb = time.monotonic() + 1
            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        msg = conn.recv_match(blocking=True, timeout=0.1)
        if msg is None or msg.get_type() == "BAD_DATA":
            continue
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if msg.autopilot == M.MAV_AUTOPILOT_INVALID:
                continue
            mode = MODES.get(msg.custom_mode, msg.custom_mode)
            armed = bool(msg.base_mode & 128)
            if (mode, armed) != (state["mode"], state["armed"]):
                state["mode"], state["armed"] = mode, armed
                log("mode", f"{mode} {'ARMED' if armed else 'disarmed'}")
            if msg.system_status != state["sysstat"]:
                state["sysstat"] = msg.system_status
                log("hb", f"system_status={msg.system_status}")
        if kind == "STATUSTEXT":
            log("text", msg.text)
        if kind == "COMMAND_ACK":
            log("ack", f"cmd={msg.command} result={msg.result}")
        last[kind] = msg


def watch(seconds, stop=None):
    global shown
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pump(0.5)
        now = set(healthlib.assess(last))
        for item in sorted(now - shown):
            log("+" + item[0], item[1])
        for item in sorted(shown - now):
            log("-" + item[0], item[1])
        shown = now
        if stop and stop():
            return True
    return False


def command(cmd, *params, wait=5):
    p = list(params) + [0] * (7 - len(params))
    last.pop("COMMAND_ACK", None)
    conn.mav.command_long_send(1, 1, cmd, 0, *p)
    end = time.monotonic() + wait
    while time.monotonic() < end:
        pump(0.1)
        ack = last.get("COMMAND_ACK")
        if ack is not None and ack.command == cmd:
            return ack.result
    return None


def set_param(name, value):
    last.pop("PARAM_VALUE", None)
    conn.mav.param_set_send(1, 1, name.encode(), float(value), M.MAV_PARAM_TYPE_REAL32)
    pump(1)
    echo = last.get("PARAM_VALUE")
    log("param", f"{name} = {value} (echo {getattr(echo, 'param_id', None)}={getattr(echo, 'param_value', None)})")


def ekf_flags():
    m = last.get("EKF_STATUS_REPORT")
    return m.flags if m else 0


def ekf_line():
    m = last.get("EKF_STATUS_REPORT")
    g = last.get("GPS_RAW_INT")
    s = last.get("SYS_STATUS")
    parts = []
    if m:
        parts.append(f"ekf flags=0x{m.flags:04x} vel={m.velocity_variance:.2f} pos={m.pos_horiz_variance:.2f}"
                     f" hgt={m.pos_vert_variance:.2f} mag={m.compass_variance:.2f}")
    if g:
        parts.append(f"gps fix={g.fix_type} sats={g.satellites_visible}")
    if s:
        parts.append(f"sys present=0x{s.onboard_control_sensors_present:08x} enabled=0x{s.onboard_control_sensors_enabled:08x}"
                     f" health=0x{s.onboard_control_sensors_health:08x}")
    return " | ".join(parts)


def main():
    conn.wait_heartbeat(timeout=30)
    for mid in STREAMS.values():
        command(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1_000_000)
    print("== 0. baseline (wait for EKF absolute position and prearm ok)")
    ok = watch(120, lambda: ekf_flags() & 0x10 and healthlib.prearm_ok(
        getattr(last.get("SYS_STATUS"), "onboard_control_sensors_health", 0)))
    log("baseline", f"ok={bool(ok)} {ekf_line()}")
    watch(3)

    print("== 1. GPS disabled on the ground")
    set_param("SIM_GPS_DISABLE", 1)
    for _ in range(8):
        watch(5)
        log("state", ekf_line())
    log("mode-set", f"LOITER result={command(M.MAV_CMD_DO_SET_MODE, 1, 5)}")
    log("arm", f"result={command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)}")
    watch(5)
    set_param("SIM_GPS_DISABLE", 0)
    ok = watch(120, lambda: ekf_flags() & 0x10 and not healthlib.assess(last))
    log("recovered", f"ok={bool(ok)} {ekf_line()}")
    watch(10)

    print("== 2. take off in GUIDED")
    log("mode-set", f"GUIDED result={command(M.MAV_CMD_DO_SET_MODE, 1, 4)}")
    for _ in range(10):
        r = command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        log("arm", f"result={r}")
        if r == 0:
            break
        watch(3)
    log("takeoff", f"result={command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 10)}")
    watch(25, lambda: getattr(last.get("GLOBAL_POSITION_INT"), "relative_alt", 0) > 9000)
    watch(5)
    v = last.get("VIBRATION")
    log("vibe", f"hover: x={v.vibration_x:.2f} y={v.vibration_y:.2f} z={v.vibration_z:.2f} "
                f"clip={v.clipping_0},{v.clipping_1},{v.clipping_2}" if v else "no VIBRATION")

    print("== 3. vibration (SIM_VIB_FREQ_X/Y/Z + SIM_ACCn_RND)")
    for p in ("SIM_ACC1_RND", "SIM_ACC2_RND", "SIM_ACC3_RND"):
        set_param(p, 30)
    for p in ("SIM_VIB_FREQ_X", "SIM_VIB_FREQ_Y", "SIM_VIB_FREQ_Z"):
        set_param(p, 80)
    prev = last.get("VIBRATION")
    for _ in range(8):
        watch(2)
        v = last.get("VIBRATION")
        if v:
            log("vibe", f"x={v.vibration_x:.1f} y={v.vibration_y:.1f} z={v.vibration_z:.1f} "
                        f"clip={v.clipping_0},{v.clipping_1},{v.clipping_2} +{healthlib.clipping_increase(prev, v)}")
            prev = v
    log("state", ekf_line())
    for p in ("SIM_ACC1_RND", "SIM_ACC2_RND", "SIM_ACC3_RND", "SIM_VIB_FREQ_X", "SIM_VIB_FREQ_Y", "SIM_VIB_FREQ_Z"):
        set_param(p, 0)
    watch(10)

    print("== 4. GPS disabled while hovering in GUIDED")
    mode_before = state["mode"]
    set_param("SIM_GPS_DISABLE", 1)
    t = time.monotonic()
    changed = False
    for _ in range(18):
        changed = watch(5, lambda: state["mode"] != mode_before)
        log("state", ekf_line())
        if changed:
            break
    log("result", f"mode {mode_before} -> {state['mode']} after {time.monotonic() - t:.1f} s" if changed
                  else "no mode change in 90 s")
    for _ in range(4):
        watch(5)
        log("state", ekf_line())
    set_param("SIM_GPS_DISABLE", 0)
    watch(120, lambda: not state["armed"])
    watch(10)
    log("end", ekf_line())


if __name__ == "__main__":
    main()
