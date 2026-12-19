"""單執行緒的 MAVLink 連線管理：送心跳、判斷斷線與重連、偵測飛控重開機。

用法：建立 Link 之後反覆呼叫 pump()；所有收送都在呼叫 pump() 的那條執行緒，
不用上鎖（pymavlink 的連線物件不是執行緒安全的）。"""
import math
import struct
import time

from pymavlink import mavutil

M = mavutil.mavlink

PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO",
            5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED"}
PX4_AUTO = {1: "READY", 2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL",
            6: "LAND", 8: "FOLLOW_TARGET", 9: "PRECLAND", 10: "VTOL_TAKEOFF"}


def px4_mode(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = PX4_MAIN.get(main, f"main{main}")
    return name + "." + PX4_AUTO.get(sub, f"sub{sub}") if main == 4 else name


class Link:
    WAITING, CONNECTED, LOST = "WAITING", "CONNECTED", "LOST"

    def __init__(self, url, timeout=3.0, mav_type=M.MAV_TYPE_GCS,
                 sysid=255, compid=190, on_event=None):
        self.conn = mavutil.mavlink_connection(url, source_system=sysid,
                                               source_component=compid)
        self.timeout = timeout
        self.mav_type = mav_type
        self.send_heartbeat = True          # 設成 False 就模擬「我們這端斷線」
        self.on_event = on_event or (lambda kind, detail: None)
        self.state = self.WAITING
        self.target = None                  # (sysid, compid) of the autopilot
        self.mode = None
        self.armed = False
        self.statustext = []                # [(monotonic time, text)]
        self.last = {}                      # 最新一則各型訊息
        self._last_hb = 0.0
        self._next_send = 0.0
        self._boot_ms = None

    # ---- 主迴圈 ----------------------------------------------------------
    def pump(self, duration=0.1):
        end = time.monotonic() + duration
        while True:
            now = time.monotonic()
            if now >= self._next_send:
                self._next_send = now + 1.0
                if self.send_heartbeat:
                    self.conn.mav.heartbeat_send(self.mav_type, M.MAV_AUTOPILOT_INVALID,
                                                 0, 0, M.MAV_STATE_ACTIVE)
            msg = self.conn.recv_match(blocking=True,
                                       timeout=max(0.0, min(0.1, end - now)))
            if msg is not None:
                self._handle(msg)
            if (self.state == self.CONNECTED
                    and time.monotonic() - self._last_hb > self.timeout):
                self.state = self.LOST
                self.on_event("lost", f"{self.timeout:.0f} 秒沒有飛控心跳")
            if time.monotonic() >= end:
                return

    def _handle(self, msg):
        kind = msg.get_type()
        if kind == "BAD_DATA":
            return
        src = (msg.get_srcSystem(), msg.get_srcComponent())
        if kind == "HEARTBEAT":
            if msg.autopilot == M.MAV_AUTOPILOT_INVALID:
                return                      # 地面站、相機、雲台…不是飛控
            if self.target is None:
                self.target = src
                self.conn.target_system, self.conn.target_component = src
            if src != self.target:
                return
            self._last_hb = time.monotonic()
            if self.state != self.CONNECTED:
                first = self.state == self.WAITING
                self.state = self.CONNECTED
                self.on_event("connected" if first else "regained", f"系統 {src[0]}")
            mode = px4_mode(msg.custom_mode)
            armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if (mode, armed) != (self.mode, self.armed):
                self.mode, self.armed = mode, armed
                self.on_event("mode", f"{mode}{'（已解鎖）' if armed else ''}")
        if self.target is None or src[0] != self.target[0]:
            return
        self.last[kind] = msg
        if kind == "PARAM_VALUE":
            # 依名字另存一份：PX4 改完參數約 5 ms 後，會把還沒存檔的參數再廣播一輪，
            # 「最新一則 PARAM_VALUE」常常已經是別的參數（2026-12-19 在 v1.17.0 SITL 實測）
            pid = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore")
            self.last["PARAM_VALUE " + pid.rstrip("\x00")] = msg
        if kind == "STATUSTEXT":
            self.statustext.append((time.monotonic(), msg.text))
            self.on_event("text", msg.text)
        boot_ms = getattr(msg, "time_boot_ms", None)
        if boot_ms is not None and src == self.target:
            # 開機時間大幅倒退 = 飛控重開機，串流頻率等設定都要重做
            if self._boot_ms is not None and boot_ms + 5000 < self._boot_ms:
                self.on_event("reboot", f"time_boot_ms {self._boot_ms} → {boot_ms}")
            self._boot_ms = boot_ms

    # ---- 輔助 ------------------------------------------------------------
    def wait(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump(0.1)
            if predicate():
                return
        raise TimeoutError(f"{timeout:.0f} 秒內等不到：{what}")

    def command(self, cmd, params, retry_for=0.0):
        p = list(params) + [0.0] * (7 - len(params))
        deadline = time.monotonic() + retry_for
        while True:
            self.last.pop("COMMAND_ACK", None)
            self.conn.mav.command_long_send(*self.target, cmd, 0, *p)
            self.wait(lambda: getattr(self.last.get("COMMAND_ACK"), "command", None) == cmd,
                      5, f"指令 {cmd} 的 COMMAND_ACK")
            result = self.last["COMMAND_ACK"].result
            if result == M.MAV_RESULT_ACCEPTED:
                return
            if (result == M.MAV_RESULT_TEMPORARILY_REJECTED
                    and time.monotonic() < deadline):
                self.pump(1.0)
                continue
            raise RuntimeError(f"指令 {cmd} 被拒絕，result={result}")

    def command_int(self, cmd, frame, params, x, y, z):
        """COMMAND_INT：經緯度用 1e7 倍的整數，不會有 float 的精度問題。"""
        p = list(params) + [0.0] * (4 - len(params))
        self.last.pop("COMMAND_ACK", None)
        self.conn.mav.command_int_send(*self.target, frame, cmd, 0, 0, *p, x, y, z)
        self.wait(lambda: getattr(self.last.get("COMMAND_ACK"), "command", None) == cmd,
                  5, f"指令 {cmd} 的 COMMAND_ACK")
        result = self.last["COMMAND_ACK"].result
        if result != M.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f"指令 {cmd} 被拒絕，result={result}")

    def set_param(self, name, value, ptype=M.MAV_PARAM_TYPE_INT32):
        """PX4 的整數參數要把位元直接塞進 float（見參數協定篇）。"""
        raw = (struct.unpack("<f", struct.pack("<i", int(value)))[0]
               if ptype == M.MAV_PARAM_TYPE_INT32 else float(value))
        key = "PARAM_VALUE " + name
        self.last.pop(key, None)
        self.conn.mav.param_set_send(*self.target, name.encode(), raw, ptype)
        self.wait(lambda: key in self.last, 5, f"{name} 的 PARAM_VALUE")


NAN = math.nan
