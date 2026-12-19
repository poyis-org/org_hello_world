#!/usr/bin/env python3
"""Probe ArduCopter SITL for the behaviours the tutorial's "ArduPilot differences" sections describe.

Run against a bare SITL binary (no MAVProxy):
    arducopter --model + --speedup 1 --defaults copter.parm -w
    python3 ap_probe.py            # main link tcp:127.0.0.1:5760, second link 5762
Every finding is printed as a line starting with "RESULT ".
"""
import os
import struct
import sys
import time
import zlib

os.environ.setdefault("MAVLINK20", "1")
os.environ.setdefault("MAVLINK_DIALECT", "ardupilotmega")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
MAIN = os.environ.get("AP_MAIN", "tcp:127.0.0.1:5760")
SECOND = os.environ.get("AP_SECOND", "tcp:127.0.0.1:5762")


def result(key, value):
    print(f"RESULT {key}: {value}", flush=True)


def connect(url):
    m = mavutil.mavlink_connection(url, source_system=255, source_component=190, autoreconnect=True)
    m.wait_heartbeat(timeout=60)
    return m


class Link:
    def __init__(self, m):
        self.m = m
        self.last_hb = 0
        self.hb_enabled = True
        self.texts = []
        self.history = []  # (time, msg) of everything received, so nothing read during a wait is lost

    def pump(self, seconds, want=None, cond=None):
        """Read for `seconds`, keep sending GCS heartbeats at 1 Hz. Return messages of type `want`."""
        out = []
        end = time.time() + seconds
        while time.time() < end:
            if self.hb_enabled and time.time() - self.last_hb > 1:
                self.m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_hb = time.time()
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is None:
                continue
            t = msg.get_type()
            self.history.append((time.time(), msg))
            if t == "STATUSTEXT":
                self.texts.append((time.time(), msg.text))
                print(f"  STATUSTEXT: {msg.text}", flush=True)
            if want is None or t in want:
                if cond is None or cond(msg):
                    out.append(msg)
        return out

    def since(self, t0, want, cond=None):
        return [m for t, m in self.history if t >= t0 and m.get_type() in want and (cond is None or cond(m))]

    def wait(self, want, seconds, cond=None):
        end = time.time() + seconds
        while time.time() < end:
            got = self.pump(0.1, want, cond)
            if got:
                return got[0]
        return None

    def command(self, cmd, p=(0, 0, 0, 0, 0, 0, 0), timeout=5):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)
        ack = self.wait({"COMMAND_ACK"}, timeout, lambda a: a.command == cmd)
        return None if ack is None else ack.result

    def command_int(self, cmd, frame, p=(0, 0, 0, 0, 0, 0, 0), timeout=5):
        self.m.mav.command_int_send(self.m.target_system, self.m.target_component, frame, cmd, 0, 0,
                                    p[0], p[1], p[2], p[3], int(p[4]), int(p[5]), p[6])
        ack = self.wait({"COMMAND_ACK"}, timeout, lambda a: a.command == cmd)
        return None if ack is None else ack.result

    def set_param(self, name, value, ptype=M.MAV_PARAM_TYPE_REAL32):
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), value, ptype)
        return self.wait({"PARAM_VALUE"}, 5, lambda p: p.param_id == name)

    def mode(self):
        hb = self.wait({"HEARTBEAT"}, 3, lambda h: h.get_srcSystem() == self.m.target_system and h.type != M.MAV_TYPE_GCS)
        return None if hb is None else hb.custom_mode


def res_name(r):
    if r is None:
        return "no ACK"
    return M.enums["MAV_RESULT"][r].name


def rate(link, msgtype, seconds=3):
    got = link.pump(seconds, {msgtype})
    return round(len(got) / seconds, 1)


def upload(link, items, mission_type):
    m = link.m
    m.mav.mission_count_send(m.target_system, m.target_component, len(items), mission_type)
    sent = set()
    end = time.time() + 20
    while time.time() < end:
        msg = link.wait({"MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"}, 5,
                        lambda x: getattr(x, "mission_type", 0) == mission_type)
        if msg is None:
            return "timeout"
        if msg.get_type() == "MISSION_ACK":
            return M.enums["MAV_MISSION_RESULT"][msg.type].name + f" after {len(sent)} requests"
        it = items[msg.seq]
        sent.add(msg.seq)
        m.mav.mission_item_int_send(m.target_system, m.target_component, msg.seq, it[0], it[1], 0, 1,
                                    it[2], it[3], it[4], it[5], it[6], it[7], it[8], mission_type)
    return "timeout"


def download(link, mission_type):
    m = link.m
    m.mav.mission_request_list_send(m.target_system, m.target_component, mission_type)
    cnt = link.wait({"MISSION_COUNT"}, 5, lambda x: x.mission_type == mission_type)
    if cnt is None:
        return None
    items = []
    for s in range(cnt.count):
        m.mav.mission_request_int_send(m.target_system, m.target_component, s, mission_type)
        it = link.wait({"MISSION_ITEM_INT"}, 5, lambda x: x.seq == s and x.mission_type == mission_type)
        items.append(it)
    m.mav.mission_ack_send(m.target_system, m.target_component, 0, mission_type)
    return items


# ---------------- MAVFTP (minimal client) ----------------
FTP_OPS = dict(TerminateSession=1, ResetSessions=2, ListDirectory=3, OpenFileRO=4, ReadFile=5,
               CalcFileCRC32=14, BurstReadFile=15)


class Ftp:
    def __init__(self, link):
        self.link = link
        self.seq = 0

    def op(self, opcode, session=0, size=0, offset=0, data=b""):
        self.seq = (self.seq + 1) & 0xFFFF
        hdr = struct.pack("<HBBBBBBI", self.seq, session, opcode, size or len(data), 0, 0, 0, offset)
        payload = (hdr + data).ljust(251, b"\0")
        m = self.link.m
        m.mav.file_transfer_protocol_send(0, m.target_system, m.target_component, list(payload))
        msg = self.link.wait({"FILE_TRANSFER_PROTOCOL"}, 5)
        if msg is None:
            return None
        p = bytes(msg.payload)
        seq, sess, opc, sz, req, burst, _, off = struct.unpack("<HBBBBBBI", p[:12])
        return dict(ok=(opc == 128), session=sess, size=sz, offset=off, data=p[12:12 + sz], req=req)

    def listdir(self, path):
        names, off = [], 0
        while True:
            r = self.op(FTP_OPS["ListDirectory"], offset=off, data=path.encode())
            if r is None or not r["ok"]:
                return names, (None if r is None else r["data"][:1])
            entries = [e for e in r["data"].split(b"\0") if e]
            if not entries:
                return names, None
            names += [e.decode(errors="replace") for e in entries]
            off += len(entries)

    def read(self, path, limit=200000):
        r = self.op(FTP_OPS["OpenFileRO"], data=path.encode())
        if r is None or not r["ok"]:
            return None
        sess, buf = r["session"], b""
        while len(buf) < limit:
            rr = self.op(FTP_OPS["ReadFile"], session=sess, size=200, offset=len(buf))
            if rr is None or not rr["ok"] or rr["size"] == 0:
                break
            buf += rr["data"]
        self.op(FTP_OPS["TerminateSession"], session=sess)
        return buf

    def crc(self, path):
        r = self.op(FTP_OPS["CalcFileCRC32"], data=path.encode())
        if r is None or not r["ok"]:
            return None
        return struct.unpack("<I", r["data"][:4])[0]


def main():
    link = Link(connect(MAIN))
    m = link.m
    hb = link.wait({"HEARTBEAT"}, 5, lambda h: h.type != M.MAV_TYPE_GCS)
    result("heartbeat", f"sysid={hb.get_srcSystem()} compid={hb.get_srcComponent()} autopilot={hb.autopilot} "
           f"type={hb.type} base_mode={hb.base_mode} custom_mode={hb.custom_mode} mavlink_version={hb.mavlink_version}")
    result("target after wait_heartbeat", f"{m.target_system}/{m.target_component}")
    m.target_component = 1

    # 1. streams before anyone asks
    got = link.pump(4)
    kinds = sorted({x.get_type() for x in got})
    result("messages in 4 s with no stream request", ",".join(kinds))

    r = link.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, (M.MAVLINK_MSG_ID_ATTITUDE, 100000, 0, 0, 0, 0, 0))
    result("SET_MESSAGE_INTERVAL ATTITUDE 10Hz", f"{res_name(r)}, measured {rate(link, 'ATTITUDE')} Hz")
    m.mav.request_data_stream_send(m.target_system, m.target_component, M.MAV_DATA_STREAM_EXTRA1, 4, 1)
    result("after REQUEST_DATA_STREAM EXTRA1 4Hz", f"ATTITUDE {rate(link, 'ATTITUDE')} Hz")
    m.mav.request_data_stream_send(m.target_system, m.target_component, M.MAV_DATA_STREAM_ALL, 4, 1)
    link.pump(2)

    # 2. AUTOPILOT_VERSION, AVAILABLE_MODES, event/metadata requests
    r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0))
    av = link.wait({"AUTOPILOT_VERSION"}, 3)
    if av:
        caps = [e.name.replace("MAV_PROTOCOL_CAPABILITY_", "") for v, e in M.enums["MAV_PROTOCOL_CAPABILITY"].items()
                if v and av.capabilities & v and not e.name.endswith("ENUM_END")]
        result("AUTOPILOT_VERSION capabilities", ",".join(caps))
        sw = av.flight_sw_version
        result("flight_sw_version", f"{sw >> 24}.{(sw >> 16) & 0xff}.{(sw >> 8) & 0xff}")
    r = link.command(M.MAV_CMD_REQUEST_MESSAGE, (435, 0, 0, 0, 0, 0, 0))  # AVAILABLE_MODES
    modes = link.pump(3, {"AVAILABLE_MODES"})
    result("REQUEST_MESSAGE AVAILABLE_MODES", f"{res_name(r)}, got {len(modes)} AVAILABLE_MODES; first: " +
           ", ".join(f"{x.custom_mode}={x.mode_name}(std {x.standard_mode})" for x in modes[:6]))
    for mid, name in ((411, "CURRENT_EVENT_SEQUENCE"), (397, "COMPONENT_METADATA"), (395, "COMPONENT_INFORMATION")):
        result(f"REQUEST_MESSAGE {name}", res_name(link.command(M.MAV_CMD_REQUEST_MESSAGE, (mid, 0, 0, 0, 0, 0, 0))))
    result("DO_SET_STANDARD_MODE", res_name(link.command(262, (M.MAV_STANDARD_MODE_POSITION_HOLD if hasattr(M, 'MAV_STANDARD_MODE_POSITION_HOLD') else 1, 0, 0, 0, 0, 0, 0))))

    # 3. parameters
    m.mav.param_request_list_send(m.target_system, m.target_component)
    t0 = time.time()
    seen, total = set(), None
    while time.time() - t0 < 120:
        p = link.wait({"PARAM_VALUE"}, 5)
        if p is None:
            break
        total = p.param_count
        seen.add(p.param_index)
        if len(seen) >= total:
            break
    result("PARAM_REQUEST_LIST", f"{len(seen)}/{total} params in {time.time() - t0:.1f} s")
    p = link.set_param("LOG_BITMASK", 180222, M.MAV_PARAM_TYPE_INT32)
    raw = struct.pack("<f", p.param_value) if p else b""
    result("PARAM_SET LOG_BITMASK=180222 (INT32)", f"echo value={p.param_value if p else None} type={p.param_type if p else None} "
           f"index={p.param_index if p else None} float_bytes={raw.hex()}")
    m.mav.param_set_send(m.target_system, m.target_component, b"NO_SUCH_PARAM", 1, M.MAV_PARAM_TYPE_REAL32)
    got = link.pump(2)
    result("PARAM_SET unknown name", ",".join(sorted({x.get_type() for x in got} & {"PARAM_VALUE", "PARAM_ERROR", "STATUSTEXT"})) or "nothing")
    for name in ("MAV_SYSID", "MAV_GCS_SYSID", "SYSID_THISMAV", "SYSID_MYGCS", "SYSID_ENFORCE", "MAV1_EXTRA1", "SR0_EXTRA1",
                 "ARMING_CHECK", "FENCE_ALT_MAX_TP", "FENCE_MARGIN_XY", "SIM_GPS_DISABLE", "SIM_GPS1_ENABLE", "FS_GCS_ENABLE",
                 "FS_GCS_TIMEOUT", "GUID_TIMEOUT", "FENCE_ACTION", "FENCE_TYPE", "RALLY_LIMIT_KM", "ARMING_SKIPCHK"):
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        pv = link.wait({"PARAM_VALUE"}, 2, lambda x, n=name: x.param_id == n)
        result(f"param {name}", "missing" if pv is None else pv.param_value)

    # 4. MAVFTP
    ftp = Ftp(link)
    ftp.op(FTP_OPS["ResetSessions"])
    for path in ("/", "@SYS", "@MISSION", "logs", "APM/LOGS"):
        names, err = ftp.listdir(path)
        result(f"FTP list {path}", f"{names[:12]} err={err}")
    pck = ftp.read("@PARAM/param.pck")
    if pck:
        magic, n, tot = struct.unpack("<HHH", pck[:6])
        result("FTP @PARAM/param.pck", f"{len(pck)} bytes magic=0x{magic:04x} num={n} total={tot}")
    data = ftp.read("@SYS/uarts.txt")
    if data is not None:
        crc = ftp.crc("@SYS/uarts.txt")
        mine = zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF
        result("FTP CalcFileCRC32 @SYS/uarts.txt", f"fc=0x{crc or 0:08x} local(~zlib.crc32(buf,0xFFFFFFFF))=0x{mine:08x} "
               f"plain_zlib=0x{zlib.crc32(data):08x} len={len(data)} (file may change between reads)")
    m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
    logs = link.pump(3, {"LOG_ENTRY"})
    result("LOG_REQUEST_LIST", f"{len(logs)} LOG_ENTRY; num_logs={logs[0].num_logs if logs else 0}")

    # 5. signing: set a key over channel 0 (USB-like), then talk on the second port
    key = bytes(range(32))
    link.wait({"HEARTBEAT"}, 2)
    m.mav.setup_signing_send(m.target_system, m.target_component, list(key), int((time.time() - 1420070400) * 1e5))
    link.pump(1)
    second = Link(connect(SECOND))
    second.m.target_component = 1
    r_unsigned = second.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0), timeout=3)
    tele = len(second.pump(2, {"ATTITUDE", "HEARTBEAT", "SYS_STATUS"}))
    result("signing on: unsigned command on port 5762", f"{res_name(r_unsigned)}; telemetry msgs in 2 s: {tele}")
    second.m.setup_signing(key, sign_outgoing=True)
    r_signed = second.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0), timeout=3)
    result("signing on: signed command on port 5762", res_name(r_signed))
    r0 = link.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0), timeout=3)
    result("signing on: unsigned command on port 5760 (channel 0)", res_name(r0))
    m.mav.setup_signing_send(m.target_system, m.target_component, [0] * 32, 0)
    link.pump(1)
    second.m.disable_signing()
    r_after = second.command(M.MAV_CMD_REQUEST_MESSAGE, (M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0), timeout=3)
    result("signing off (zero key): unsigned command on 5762", res_name(r_after))
    second.hb_enabled = False

    # 6. fence + rally upload through the mission protocol
    home = link.wait({"HOME_POSITION"}, 2) or None
    gp = link.wait({"GLOBAL_POSITION_INT"}, 5)
    lat, lon = gp.lat, gp.lon
    fence = [(M.MAV_FRAME_GLOBAL, M.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, 200, 0, 0, 0, lat, lon, 0)]
    result("fence upload (circle inclusion r=200)", upload(link, fence, M.MAV_MISSION_TYPE_FENCE))
    rally = [(M.MAV_FRAME_GLOBAL_RELATIVE_ALT, M.MAV_CMD_NAV_RALLY_POINT, 0, 0, 0, 0, lat + 8000, lon, 30)]
    result("rally upload (1 point ~89 m north, 30 m)", upload(link, rally, M.MAV_MISSION_TYPE_RALLY))
    result("param RALLY_TOTAL", link.set_param("RALLY_TOTAL", 1).param_value)
    fs = link.wait({"FENCE_STATUS"}, 3)
    result("FENCE_STATUS before FENCE_ENABLE", "none" if fs is None else str(fs))

    # 7. mission: seq 0 = home
    msn = [
        (M.MAV_FRAME_GLOBAL, M.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat + 1000, lon + 1000, 123),  # seq 0 "home"
        (M.MAV_FRAME_GLOBAL_RELATIVE_ALT, M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 10),
        (M.MAV_FRAME_GLOBAL_RELATIVE_ALT, M.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat + 3000, lon, 10),
        (M.MAV_FRAME_GLOBAL_RELATIVE_ALT, M.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat + 3000, lon + 3000, 10),
    ]
    result("mission upload (4 items, seq0 fake home)", upload(link, msn, M.MAV_MISSION_TYPE_MISSION))
    back = download(link, M.MAV_MISSION_TYPE_MISSION)
    if back:
        result("mission readback count", len(back))
        result("mission readback seq0", f"lat={back[0].x} lon={back[0].y} alt={back[0].z} (we sent lat={lat + 1000} alt=123; vehicle lat={lat})")

    # 8. commands before arming
    result("NAV_TAKEOFF while disarmed in STABILIZE", res_name(link.command(M.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, 10))))
    result("DO_REPOSITION via COMMAND_LONG", res_name(link.command(M.MAV_CMD_DO_REPOSITION, (-1, 0, 0, 0, lat / 1e7, lon / 1e7, 20))))
    result("DO_SET_MODE base_mode=0 custom=4", res_name(link.command(M.MAV_CMD_DO_SET_MODE, (0, 4, 0, 0, 0, 0, 0))))
    result("DO_SET_MODE base_mode=1 custom=4 (GUIDED)", res_name(link.command(M.MAV_CMD_DO_SET_MODE, (1, 4, 0, 0, 0, 0, 0))))
    result("custom_mode after", link.mode())

    # wait until prearm passes
    t0 = time.time()
    while time.time() - t0 < 180:
        ss = link.wait({"SYS_STATUS"}, 2)
        if ss and ss.onboard_control_sensors_health & M.MAV_SYS_STATUS_PREARM_CHECK:
            break
    result("prearm healthy after", f"{time.time() - t0:.0f} s")
    prearm = [t for _, t in link.texts if t.startswith("PreArm")]
    result("PreArm STATUSTEXT seen", f"{len(prearm)} e.g. {prearm[:3]}")

    # 9. arm + takeoff in GUIDED, setpoints, GUID_TIMEOUT
    result("ARM in GUIDED", res_name(link.command(M.MAV_CMD_COMPONENT_ARM_DISARM, (1, 0, 0, 0, 0, 0, 0))))
    result("NAV_TAKEOFF 10 m via COMMAND_LONG in GUIDED", res_name(link.command(M.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, 10))))
    link.wait({"GLOBAL_POSITION_INT"}, 30, lambda g: g.relative_alt > 9500)
    tm = 0b0000110111000111  # velocity only, yaw ignored
    for _ in range(30):
        m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component, M.MAV_FRAME_LOCAL_NED,
                                                 tm, 0, 0, 0, 2.0, 0, 0, 0, 0, 0, 0, 0)
        link.pump(0.1)
    v0 = link.wait({"LOCAL_POSITION_NED"}, 2)
    samples = []
    t0 = time.time()
    while time.time() - t0 < 6:
        lp = link.wait({"LOCAL_POSITION_NED"}, 1)
        if lp:
            samples.append((round(time.time() - t0, 1), round(lp.vx, 2)))
    result("velocity setpoint 2 m/s north then stop sending (t, vx)",
           f"start vx={v0.vx:.2f}; " + " ".join(f"{t}:{v}" for t, v in samples[::5]))
    result("DO_REPOSITION via COMMAND_INT in GUIDED", res_name(link.command_int(M.MAV_CMD_DO_REPOSITION, M.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                                                                             (-1, 0, 0, 0, lat, lon, 15))))
    link.pump(8)

    # 10. GCS failsafe: stop our heartbeats
    link.set_param("FS_GCS_ENABLE", 1)
    link.hb_enabled = False
    t0 = time.time()
    link.texts.clear()
    mode_seen = None
    while time.time() - t0 < 12:
        cm = link.mode()
        if cm is not None and cm != 4:
            mode_seen = (round(time.time() - t0, 1), cm)
            break
    result("stop GCS heartbeat (FS_GCS_ENABLE=1, FS_GCS_TIMEOUT=5)", f"mode change {mode_seen}; texts {[t for _, t in link.texts]}")
    link.hb_enabled = True
    link.texts.clear()
    link.pump(4)
    result("heartbeat back", f"custom_mode={link.mode()} texts {[t for _, t in link.texts]}")

    # 11. AUTO mission, count MISSION_ITEM_REACHED
    link.command(M.MAV_CMD_DO_SET_MODE, (1, 4, 0, 0, 0, 0, 0))
    link.pump(10)
    result("switch to AUTO in air", res_name(link.command(M.MAV_CMD_DO_SET_MODE, (1, 3, 0, 0, 0, 0, 0))))
    reached = {}
    t0 = time.time()
    while time.time() - t0 < 90:
        msg = link.wait({"MISSION_ITEM_REACHED"}, 1)
        if msg:
            reached[msg.seq] = reached.get(msg.seq, 0) + 1
    result("MISSION_ITEM_REACHED counts by seq", reached)
    cur = link.wait({"MISSION_CURRENT"}, 3)
    result("MISSION_CURRENT", str(cur))
    result("RTL", res_name(link.command(M.MAV_CMD_DO_SET_MODE, (1, 6, 0, 0, 0, 0, 0))))
    link.pump(5)
    texts = sorted({t for _, t in link.texts})
    result("STATUSTEXT seen (unique, last part)", texts[-15:])


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # keep going so the log shows what we had
        result("probe crashed", repr(exc))
        raise
