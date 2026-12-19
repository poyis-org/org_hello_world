#!/usr/bin/env python3
"""Second ArduCopter SITL probe: modes list, full param download, FTP CRC on a static file,
logs, routing between two links, servo gimbal and camera. Expects SITL started with
ap_extra.parm (servo mount + servo camera, LOG_DISARMED=1). Prints "RESULT " lines."""
import os
import struct
import time
import zlib

os.environ.setdefault("MAVLINK20", "1")
os.environ["MAVLINK_DIALECT"] = "all"  # AVAILABLE_MODES lives in development.xml, which all.xml includes
from pymavlink import mavutil  # noqa: E402

from ap_probe import Link, Ftp, FTP_OPS, connect, res_name, result  # noqa: E402

M = mavutil.mavlink


def main():
    link = Link(connect("tcp:127.0.0.1:5760"))
    m = link.m
    m.target_component = 1
    unknown = {}
    link.pump(2)

    # AVAILABLE_MODES with the pymavlink built from ArduPilot's own message definitions
    r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AVAILABLE_MODES, 0, 0, 0, 0, 0, 0))
    modes = link.pump(4, {"AVAILABLE_MODES"})
    result("AVAILABLE_MODES", f"{res_name(r)}; {len(modes)} msgs; " + ", ".join(
        f"{x.custom_mode}={x.mode_name}/std{x.standard_mode}/prop{x.properties}" for x in modes))
    mon = link.wait({"AVAILABLE_MODES_MONITOR"}, 7)
    result("AVAILABLE_MODES_MONITOR after request", "none" if mon is None else f"seq={mon.seq}")

    # full parameter download over PARAM_REQUEST_LIST
    m.mav.param_request_list_send(m.target_system, m.target_component)
    t0 = time.time()
    seen, total, last = set(), None, time.time()
    while time.time() - t0 < 300 and time.time() - last < 20:
        p = link.wait({"PARAM_VALUE"}, 1)
        if p is None:
            continue
        last = time.time()
        total = p.param_count
        if p.param_index < 65535:
            seen.add(p.param_index)
        if total and len(seen) >= total:
            break
    result("PARAM_REQUEST_LIST full", f"{len(seen)}/{total} in {time.time() - t0:.1f} s (SITL TCP, no streams requested)")

    # FTP: CRC on a static ROMFS file, mission files
    ftp = Ftp(link)
    ftp.op(FTP_OPS["ResetSessions"])
    names, err = ftp.listdir("@ROMFS")
    result("FTP list @ROMFS", f"{names[:10]} err={err}")
    files = [n[1:].split("\t")[0] for n in names if n.startswith("F")]
    for fname in files[:2]:
        path = "@ROMFS/" + fname
        data = ftp.read(path)
        crc = ftp.crc(path)
        if data is None or crc is None:
            result(f"FTP CRC {path}", f"read={data is not None} crc={crc}")
            continue
        raw0 = zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF  # init 0, no final xor
        tut = (~zlib.crc32(data, 0xFFFFFFFF)) & 0xFFFFFFFF  # formula in the tutorial's deep_ftp
        result(f"FTP CRC {path}", f"len={len(data)} fc=0x{crc:08x} init0_noxor=0x{raw0:08x} "
               f"tutorial_formula=0x{tut:08x} zlib=0x{zlib.crc32(data):08x}")
    for path in ("@MISSION/mission.dat", "@MISSION/fence.dat", "@MISSION/rally.dat"):
        data = ftp.read(path)
        result(f"FTP read {path}", "fail" if data is None else f"{len(data)} bytes head={data[:10].hex()}")

    # routing: a heartbeat from another system on port 5762 shows up on port 5760?
    other = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=77, source_component=191)
    for _ in range(4):
        other.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        link.pump(0.5)
    fwd = link.wait({"HEARTBEAT"}, 3, lambda h: h.get_srcSystem() == 77)
    result("routing: HB from sysid 77 on 5762 seen on 5760", fwd is not None)
    # a command addressed to sysid 77 sent on 5760 is forwarded to 5762?
    m.mav.command_long_send(77, 191, M.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
    got = None
    end = time.time() + 3
    while time.time() < end:
        x = other.recv_match(type="COMMAND_LONG", blocking=True, timeout=0.5)
        if x and x.target_system == 77:
            got = x
            break
        link.pump(0.1)
    result("routing: COMMAND_LONG for sysid 77 forwarded to 5762", got is not None)

    # camera and servo gimbal
    for mid, name in ((M.MAVLINK_MSG_ID_CAMERA_INFORMATION, "CAMERA_INFORMATION"),
                      (M.MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION, "GIMBAL_MANAGER_INFORMATION"),
                      (M.MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS, "GIMBAL_MANAGER_STATUS")):
        r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (mid, 0, 0, 0, 0, 0, 0))
        msg = link.wait({name}, 3)
        result(f"REQUEST_MESSAGE {name}", f"{res_name(r)}; {msg}")
    r = link.command(M.MAV_CMD_IMAGE_START_CAPTURE, (0, 0, 1, 0, 0, 0, 0))
    fb = link.wait({"CAMERA_FEEDBACK", "CAMERA_IMAGE_CAPTURED"}, 3)
    result("IMAGE_START_CAPTURE single", f"{res_name(r)}; next feedback msg: {None if fb is None else fb.get_type()}")
    r = link.command(M.MAV_CMD_DO_DIGICAM_CONTROL, (0, 0, 0, 0, 1, 0, 0))
    fb = link.wait({"CAMERA_FEEDBACK"}, 3)
    result("DO_DIGICAM_CONTROL shoot", f"{res_name(r)}; CAMERA_FEEDBACK={'yes' if fb else 'no'}")
    r1 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, (-2, -2, -1, -1, 0, 0, 0))
    st = link.wait({"GIMBAL_MANAGER_STATUS"}, 3)
    r2 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, (-45, 0, float("nan"), float("nan"), 0, 0, 0))
    link.pump(3)
    att = link.wait({"GIMBAL_DEVICE_ATTITUDE_STATUS", "MOUNT_STATUS"}, 3)
    if att is not None and att.get_type() == "GIMBAL_DEVICE_ATTITUDE_STATUS":
        q = att.q
        import math
        pitch = math.degrees(math.asin(max(-1, min(1, 2 * (q[0] * q[2] - q[3] * q[1])))))
        desc = f"GIMBAL_DEVICE_ATTITUDE_STATUS pitch={pitch:.1f} deg"
    else:
        desc = str(att)
    result("gimbal configure -2 then PITCHYAW -45", f"configure={res_name(r1)} status={st} pitchyaw={res_name(r2)} {desc}")
    r3 = link.command(M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, (-10, 0, float("nan"), float("nan"), 0, 0, 0))
    link.pump(3)
    att = link.wait({"GIMBAL_DEVICE_ATTITUDE_STATUS"}, 3)
    result("second PITCHYAW -10 (owner not enforced?)", f"{res_name(r3)}; {att is not None}")

    # logs: arm briefly so a log exists, then list
    link.command(M.MAV_CMD_DO_SET_MODE, (1, 4, 0, 0, 0, 0, 0))
    t0 = time.time()
    while time.time() - t0 < 120:
        ss = link.wait({"SYS_STATUS"}, 2)
        if ss and ss.onboard_control_sensors_health & M.MAV_SYS_STATUS_PREARM_CHECK:
            break
    result("ARM", res_name(link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, (1, 0, 0, 0, 0, 0, 0))))
    link.pump(3)
    m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
    logs = link.pump(3, {"LOG_ENTRY"})
    result("LOG_REQUEST_LIST while armed", f"{len(logs)} LOG_ENTRY, texts={[t for _, t in link.texts[-3:]]}")
    result("DISARM", res_name(link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, (0, 0, 0, 0, 0, 0, 0))))
    link.pump(2)
    m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
    logs = link.pump(3, {"LOG_ENTRY"})
    result("LOG_REQUEST_LIST disarmed", ", ".join(f"id{x.id} {x.size}B" for x in logs))
    for path in ("logs", "/logs", "APM/LOGS"):
        names, err = ftp.listdir(path)
        result(f"FTP list {path}", f"{names[:6]} err={err}")
    result("unknown msg ids", unknown)


if __name__ == "__main__":
    main()
