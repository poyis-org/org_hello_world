#!/usr/bin/env python3
"""地理圍欄與集結點工具：離線檢查、上傳、下載、清除。

用法：
  python3 plan_tool.py check  plan.json --home 24.7870 120.9970
  python3 plan_tool.py upload plan.json
  python3 plan_tool.py download > plan.json
  python3 plan_tool.py clear

plan.json 的格式：
{
  "fence": [
    {"type": "polygon", "inclusion": true,  "points": [[lat, lon], ...]},
    {"type": "circle",  "inclusion": false, "center": [lat, lon], "radius": 20}
  ],
  "rally": [{"lat": 24.79, "lon": 120.99, "alt": 0}]
}
上半部是純 Python（不需要 pymavlink），可以單獨測試。
"""
import argparse
import json
import math
import sys
import time

# ---- MAVLink 編號（common.xml），寫死在這裡，離線檢查不必 import pymavlink ----
FENCE_RETURN_POINT = 5000
FENCE_POLY_INCL = 5001
FENCE_POLY_EXCL = 5002
FENCE_CIRCLE_INCL = 5003
FENCE_CIRCLE_EXCL = 5004
RALLY_POINT = 5100
FRAME_GLOBAL = 0
FRAME_GLOBAL_RELATIVE_ALT = 3
MISSION_TYPE_FENCE = 1
MISSION_TYPE_RALLY = 2
MISSION_TYPE_ALL = 255


# =========================== 編碼與解碼 ===========================
def fence_to_items(fence):
    """圖形 → 任務項目。多邊形每個頂點一張，param1 都是頂點數；圓一張，param1 是半徑。"""
    items = []
    for shape in fence:
        if shape["type"] == "polygon":
            cmd = FENCE_POLY_INCL if shape["inclusion"] else FENCE_POLY_EXCL
            n = len(shape["points"])
            for lat, lon in shape["points"]:
                items.append({"command": cmd, "frame": FRAME_GLOBAL, "param1": n,
                              "x": deg_to_int(lat), "y": deg_to_int(lon), "z": 0.0})
        elif shape["type"] == "circle":
            cmd = FENCE_CIRCLE_INCL if shape["inclusion"] else FENCE_CIRCLE_EXCL
            lat, lon = shape["center"]
            items.append({"command": cmd, "frame": FRAME_GLOBAL,
                          "param1": float(shape["radius"]),
                          "x": deg_to_int(lat), "y": deg_to_int(lon), "z": 0.0})
        else:
            raise ValueError(f"不認得的圖形 {shape['type']}")
    return items


def items_to_fence(items):
    """任務項目 → 圖形。照 param1 的頂點數把連續的頂點收成一個多邊形。"""
    fence, i = [], 0
    while i < len(items):
        it = items[i]
        cmd = it["command"]
        if cmd in (FENCE_POLY_INCL, FENCE_POLY_EXCL):
            n = int(it["param1"])
            group = items[i:i + n]
            if n < 3 or len(group) < n or any(g["command"] != cmd or int(g["param1"]) != n
                                             for g in group):
                raise ValueError(f"第 {i} 張起的多邊形頂點數對不上")
            fence.append({"type": "polygon", "inclusion": cmd == FENCE_POLY_INCL,
                          "points": [[int_to_deg(g["x"]), int_to_deg(g["y"])] for g in group]})
            i += n
        elif cmd in (FENCE_CIRCLE_INCL, FENCE_CIRCLE_EXCL):
            fence.append({"type": "circle", "inclusion": cmd == FENCE_CIRCLE_INCL,
                          "center": [int_to_deg(it["x"]), int_to_deg(it["y"])],
                          "radius": it["param1"]})
            i += 1
        else:
            raise ValueError(f"第 {i} 張是不支援的指令 {cmd}")
    return fence


def rally_to_items(rally):
    return [{"command": RALLY_POINT, "frame": FRAME_GLOBAL_RELATIVE_ALT, "param1": 0,
             "x": deg_to_int(p["lat"]), "y": deg_to_int(p["lon"]), "z": float(p.get("alt", 0))}
            for p in rally]


def items_to_rally(items):
    # PX4 允許集結點後面接 NAV_LOITER_TO_ALT 當進場點；這個工具只取集結點本身
    return [{"lat": int_to_deg(it["x"]), "lon": int_to_deg(it["y"]), "alt": it["z"]}
            for it in items if it["command"] == RALLY_POINT]


def deg_to_int(d):
    return int(round(d * 1e7))


def int_to_deg(i):
    return i / 1e7


# =========================== 幾何 ===========================
def to_local(lat0, lon0, lat, lon):
    """經緯度 → 以 (lat0, lon0) 為原點的北、東公尺（小範圍近似）。"""
    north = (lat - lat0) * 111_320
    east = (lon - lon0) * 111_320 * math.cos(math.radians(lat0))
    return north, east


def inside_polygon(pt, poly):
    """射線法：從點往東畫一條線，數穿過幾條邊。"""
    x, y = pt
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def segments_cross(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    d1, d2 = orient(c, d, a), orient(c, d, b)
    d3, d4 = orient(a, b, c), orient(a, b, d)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def self_intersecting(poly):
    n = len(poly)
    edges = [(poly[i], poly[(i + 1) % n]) for i in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue                      # 相鄰的邊共用頂點，不算
            if segments_cross(*edges[i], *edges[j]):
                return True
    return False


def point_allowed(fence, lat, lon):
    """照 PX4 的規則判斷一個點能不能飛：
    有任何 inclusion 區時，至少要在其中一個裡面；而且不能在任何 exclusion 區裡面。"""
    had_inclusion = in_inclusion = False
    for shape in fence:
        if shape["type"] == "polygon":
            lat0, lon0 = shape["points"][0]
            poly = [to_local(lat0, lon0, a, b) for a, b in shape["points"]]
            inside = inside_polygon(to_local(lat0, lon0, lat, lon), poly)
        else:
            n, e = to_local(*shape["center"], lat, lon)
            inside = math.hypot(n, e) <= shape["radius"]
        if shape["inclusion"]:
            had_inclusion = True
            in_inclusion = in_inclusion or inside
        elif inside:
            return False
    return in_inclusion or not had_inclusion


def check_plan(plan, home=None):
    """離線檢查，回傳問題清單（空的就是沒問題）。"""
    problems = []
    for k, shape in enumerate(plan.get("fence", [])):
        if shape["type"] == "polygon":
            pts = shape["points"]
            if len(pts) < 3:
                problems.append(f"圍欄 {k}：多邊形至少要 3 個頂點")
                continue
            lat0, lon0 = pts[0]
            local = [to_local(lat0, lon0, a, b) for a, b in pts]
            if self_intersecting(local):
                problems.append(f"圍欄 {k}：多邊形的邊互相交叉")
        elif shape["type"] == "circle" and shape["radius"] <= 0:
            problems.append(f"圍欄 {k}：圓的半徑要大於 0")
    fence = plan.get("fence", [])
    if home is not None and fence and not point_allowed(fence, *home):
        problems.append("Home 不在可飛範圍內，PX4 會拒收這份圍欄")
    for k, p in enumerate(plan.get("rally", [])):
        if fence and not point_allowed(fence, p["lat"], p["lon"]):
            problems.append(f"集結點 {k} 在可飛範圍外，返航時會一路越界")
    return problems


# =========================== 跟飛控溝通 ===========================
class Vehicle:
    def __init__(self, url):
        from pymavlink import mavutil      # 只有真的要連線時才需要
        self.C = mavutil.mavlink
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.next_hb = 0.0
        while True:
            hb = self.recv("HEARTBEAT", 10)
            if hb is None:
                raise SystemExit("10 秒內沒收到飛控心跳")
            if hb.autopilot != self.C.MAV_AUTOPILOT_INVALID:
                self.sys, self.comp = hb.get_srcSystem(), hb.get_srcComponent()
                break

    def recv(self, types, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if time.monotonic() >= self.next_hb:
                self.next_hb = time.monotonic() + 1.0
                self.m.mav.heartbeat_send(self.C.MAV_TYPE_GCS, self.C.MAV_AUTOPILOT_INVALID,
                                          0, 0, self.C.MAV_STATE_ACTIVE)
            msg = self.m.recv_match(type=types, blocking=True, timeout=0.2)
            if msg is not None:
                if msg.get_type() == "STATUSTEXT":
                    print(f"[飛控訊息] {msg.text}", file=sys.stderr)
                    continue
                return msg
        return None

    def upload(self, items, mtype, retries=5):
        self.m.mav.mission_count_send(self.sys, self.comp, len(items), mtype)
        tries = 0
        while True:
            msg = self.recv(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK",
                             "STATUSTEXT"], 1.5)
            if msg is None:
                tries += 1
                if tries > retries:
                    raise SystemExit("上傳逾時")
                self.m.mav.mission_count_send(self.sys, self.comp, len(items), mtype)
                continue
            if msg.mission_type != mtype:
                continue
            if msg.get_type() == "MISSION_ACK":
                return msg.type, getattr(msg, "opaque_id", 0)
            it = items[msg.seq]
            self.m.mav.mission_item_int_send(
                self.sys, self.comp, msg.seq, it["frame"], it["command"], 0, 1,
                it["param1"], 0, 0, 0, it["x"], it["y"], it["z"], mtype)

    def download(self, mtype):
        self.m.mav.mission_request_list_send(self.sys, self.comp, mtype)
        cnt = self.recv("MISSION_COUNT", 1.5)
        if cnt is None or cnt.mission_type != mtype:
            raise SystemExit("沒收到 MISSION_COUNT")
        items = []
        for seq in range(cnt.count):
            for _ in range(5):
                self.m.mav.mission_request_int_send(self.sys, self.comp, seq, mtype)
                it = self.recv("MISSION_ITEM_INT", 1.5)
                if it is not None and it.seq == seq and it.mission_type == mtype:
                    items.append({"command": it.command, "frame": it.frame,
                                  "param1": it.param1, "x": it.x, "y": it.y, "z": it.z})
                    break
            else:
                raise SystemExit(f"第 {seq} 張下載失敗")
        self.m.mav.mission_ack_send(self.sys, self.comp, 0, mtype)
        return items

    def clear(self, mtype):
        self.m.mav.mission_clear_all_send(self.sys, self.comp, mtype)
        ack = self.recv("MISSION_ACK", 1.5)
        return None if ack is None else ack.type


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["check", "upload", "download", "clear"])
    ap.add_argument("plan", nargs="?")
    ap.add_argument("--home", nargs=2, type=float, metavar=("LAT", "LON"))
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    a = ap.parse_args()

    if a.action == "check":
        plan = json.load(open(a.plan, encoding="utf-8"))
        problems = check_plan(plan, a.home)
        print("\n".join(problems) or "沒發現問題")
        sys.exit(1 if problems else 0)

    v = Vehicle(a.url)
    if a.action == "upload":
        plan = json.load(open(a.plan, encoding="utf-8"))
        problems = check_plan(plan)
        if problems:
            raise SystemExit("離線檢查沒過：\n" + "\n".join(problems))
        for name, items, mtype in (("圍欄", fence_to_items(plan.get("fence", [])), MISSION_TYPE_FENCE),
                                   ("集結點", rally_to_items(plan.get("rally", [])), MISSION_TYPE_RALLY)):
            result, opaque = v.upload(items, mtype)
            print(f"{name}：結果 {result}，opaque_id {opaque}")
    elif a.action == "download":
        plan = {"fence": items_to_fence(v.download(MISSION_TYPE_FENCE)),
                "rally": items_to_rally(v.download(MISSION_TYPE_RALLY))}
        json.dump(plan, sys.stdout, ensure_ascii=False, indent=2)
        print()
    elif a.action == "clear":
        for name, mtype in (("圍欄", MISSION_TYPE_FENCE), ("集結點", MISSION_TYPE_RALLY)):
            print(f"清除{name}：", v.clear(mtype))


if __name__ == "__main__":
    main()
