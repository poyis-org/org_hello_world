"""相機雲台工具：找相機與雲台 → 拿控制權 → 掃描 → 定時拍照 → 補缺號 → 寫 CSV（沒有實測）"""
import argparse
import csv
import math
import os
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

C = mavutil.mavlink
NAN = float("nan")


def text(arr):
    """uint8 陣列或 bytes 轉成字串"""
    return bytes(arr).rstrip(b"\0").decode(errors="ignore")


def q_to_euler(q):
    """四元數 [w, x, y, z] 轉 roll、pitch、yaw（度）"""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(math.degrees(a) for a in (roll, pitch, yaw))


class CamGimbalTool:
    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=191)
        self.m.wait_heartbeat()
        self.sys = self.m.target_system
        self.ap = self.m.target_component or 1   # 飛控，也是雲台 manager
        self.cam = None
        self.gimbal_id = 0                       # 0 = 所有雲台
        self.images = {}                         # image_index → CAMERA_IMAGE_CAPTURED
        self.last_att = None                     # 最近一次雲台姿態

    # ---- 共用 ----
    def command(self, comp, cmd, *params, wait_ack=True, timeout=3):
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.sys, comp, cmd, 0, *p)
        if not wait_ack:
            return None
        deadline = time.time() + timeout
        while time.time() < deadline:
            ack = self.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
            if ack and ack.command == cmd:
                return ack.result
        return None

    def request(self, comp, msg_id, want, *extra, timeout=2, tries=3):
        """用 REQUEST_MESSAGE 要一則訊息，最多試 3 次"""
        for _ in range(tries):
            self.command(comp, C.MAV_CMD_REQUEST_MESSAGE, msg_id, *extra, wait_ack=False)
            deadline = time.time() + timeout
            while time.time() < deadline:
                msg = self.m.recv_match(type=want, blocking=True, timeout=0.5)
                if msg and msg.get_srcComponent() == comp:
                    return msg
        return None

    # ---- 1. 相機 ----
    def find_camera(self, listen=3):
        found = set()
        end = time.time() + listen
        while time.time() < end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if hb and hb.get_srcSystem() == self.sys and hb.type == C.MAV_TYPE_CAMERA:
                found.add(hb.get_srcComponent())
        self.cam = min(found) if found else None
        if self.cam is None:
            print("沒找到 v2 相機的心跳")
            return None
        info = self.request(self.cam, C.MAVLINK_MSG_ID_CAMERA_INFORMATION, "CAMERA_INFORMATION")
        if info:
            print(f"相機 {self.cam}：{text(info.vendor_name)} {text(info.model_name)}，"
                  f"焦距 {info.focal_length} mm，感光元件 {info.sensor_size_h}×{info.sensor_size_v} mm，"
                  f"{info.resolution_h}×{info.resolution_v} px，flags={info.flags:#x}")
        return info

    def image_count(self):
        st = self.request(self.cam, C.MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS, "CAMERA_CAPTURE_STATUS")
        return getattr(st, "image_count", None) if st else None

    # ---- 2. 雲台 ----
    def find_gimbal(self):
        info = self.request(self.ap, C.MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION,
                            "GIMBAL_MANAGER_INFORMATION")
        if not info:
            print("飛控沒回 GIMBAL_MANAGER_INFORMATION，檢查 MNT_MODE_IN")
            return None
        self.gimbal_id = info.gimbal_device_id
        d = math.degrees
        print(f"雲台 device {info.gimbal_device_id}：pitch {d(info.pitch_min):.0f}～{d(info.pitch_max):.0f} 度，"
              f"yaw {d(info.yaw_min):.0f}～{d(info.yaw_max):.0f} 度，cap_flags={info.cap_flags:#x}")
        return info

    def take_control(self):
        # 填自己的系統、元件編號；PX4 v1.17.0 把 -2 當成「飛控自己」（2026-12-19 實測）
        return self.command(self.ap, C.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
                            self.m.source_system, self.m.source_component, -1, -1, 0, 0, self.gimbal_id)

    def release_control(self):
        return self.command(self.ap, C.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
                            -3, -3, -1, -1, 0, 0, self.gimbal_id)

    def point(self, pitch, yaw, flags=0):
        return self.command(self.ap, C.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                            pitch, yaw, NAN, NAN, flags, 0, self.gimbal_id)

    def sweep(self, yaws=(-45, 0, 45, 0), pitch=-30, dwell=2):
        for y in yaws:
            self.point(pitch, y)
            time.sleep(dwell)
            self.pump(0.3)
            if self.last_att:
                _, p, yy = q_to_euler(self.last_att)
                print(f"  目標 yaw {y:>4}，實際 pitch {p:.1f}、yaw {yy:.1f}")

    # ---- 3. 收訊息 ----
    def pump(self, seconds):
        """在 seconds 秒內收照片與雲台姿態"""
        end = time.time() + seconds
        while time.time() < end:
            msg = self.m.recv_match(type=["CAMERA_IMAGE_CAPTURED", "GIMBAL_DEVICE_ATTITUDE_STATUS"],
                                    blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.get_type() == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                self.last_att = list(msg.q)
            elif msg.get_srcComponent() == self.cam:
                self.images[msg.image_index] = msg

    # ---- 4. 定時拍照 ----
    def capture(self, interval, count):
        start = self.image_count()
        r = self.command(self.cam, C.MAV_CMD_IMAGE_START_CAPTURE, 0, interval, count, 0)
        print(f"開始定時拍照：每 {interval} 秒，共 {count} 張，ACK={r}")
        self.pump(interval * count + 3)
        self.command(self.cam, C.MAV_CMD_IMAGE_STOP_CAPTURE, 0)
        if start is None and self.images:
            start = min(self.images)
        return start

    def recover(self, start, count):
        if start is None:
            print("不知道起始編號，跳過補缺號")
            return []
        missing = [i for i in range(start, start + count) if i not in self.images]
        for i in missing:
            msg = self.request(self.cam, C.MAVLINK_MSG_ID_CAMERA_IMAGE_CAPTURED,
                               "CAMERA_IMAGE_CAPTURED", i)
            if msg and msg.image_index == i:
                self.images[i] = msg
        still = [i for i in missing if i not in self.images]
        print(f"缺 {len(missing)} 張，補回 {len(missing) - len(still)} 張，仍缺 {still or '無'}")
        return still

    # ---- 5. CSV ----
    def write_csv(self, path):
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["index", "time_utc_us", "lat", "lon", "alt_msl_m", "rel_alt_m",
                        "roll_deg", "pitch_deg", "yaw_deg", "ok", "file_url"])
            for i in sorted(self.images):
                m = self.images[i]
                r, p, y = q_to_euler(m.q)
                w.writerow([i, m.time_utc, m.lat / 1e7, m.lon / 1e7, m.alt / 1000,
                            m.relative_alt / 1000, f"{r:.1f}", f"{p:.1f}", f"{y:.1f}",
                            m.capture_result, text(m.file_url)])
        print(f"寫了 {len(self.images)} 筆到 {path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    ap.add_argument("--interval", type=float, default=2.5)
    ap.add_argument("--count", type=int, default=10)
    ap.add_argument("--csv", default="geotag.csv")
    a = ap.parse_args()

    t = CamGimbalTool(a.url)
    if t.find_camera() is None:
        return
    t.find_gimbal()
    try:
        print("拿控制權：", t.take_control())
        t.sweep()
        t.point(-90, 0)                 # 鏡頭朝下
        time.sleep(3)
        start = t.capture(a.interval, a.count)
        t.recover(start, a.count)
        t.write_csv(a.csv)
    finally:
        print("放掉控制權：", t.release_control())


if __name__ == "__main__":
    main()
