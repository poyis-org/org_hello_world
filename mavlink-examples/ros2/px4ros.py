#!/usr/bin/env python3
"""MAVLink 與 ROS 2 系列共用的小工具，全部是純計算，不需要 ROS 2 或 pymavlink。

內容都對過 PX4 v1.17.0 原始碼：
- 主題名稱：src/modules/uxrce_dds_client/utilities.hpp 的 generate_topic_name()
- 有版本號的訊息：msg/versioned/*.msg 的 MESSAGE_VERSION
- 時間戳換算：Tools/msg/templates/ucdr/msg.h.em
- UXRCE_DDS_AG_IP：uxrce_dds_client.cpp 把 int32 拆成四個位元組
- 模式編號：src/modules/commander/px4_custom_mode.h
"""
import math

# ---------------------------------------------------------------------------
# 1. 主題名稱
# ---------------------------------------------------------------------------

# v1.17.0 的 dds_topics.yaml 裡，MESSAGE_VERSION 不是 0 的訊息型別（都是 1）。
# 其餘型別的版本是 0，主題名稱不加後綴。
VERSIONED_TYPES_V117 = {
    'AirspeedValidated': 1,
    'ArmingCheckReply': 1,
    'ArmingCheckRequest': 1,
    'BatteryStatus': 1,
    'Event': 1,
    'HomePosition': 1,
    'VehicleAttitudeSetpoint': 1,
    'VehicleLocalPosition': 1,
    'VehicleStatus': 1,
}


def ros_topic(base, version=0, namespace=None):
    """ROS 2 這端看到的主題名稱，例如 ros_topic('/fmu/out/vehicle_status', 1)
    -> '/fmu/out/vehicle_status_v1'。版本 0 不加後綴（PX4 和翻譯節點都這樣做）。"""
    base = '/' + base.strip('/')
    suffix = f'_v{version}' if version else ''
    if namespace:
        return '/' + namespace.strip('/') + base + suffix
    return base + suffix


def dds_topic(base, version=0, namespace=None):
    """DDS 層真正的主題名稱（Agent 的記錄裡看得到），ROS 2 會在前面加 'rt/'。"""
    return 'rt' + ros_topic(base, version, namespace)


def topic_for(base, msg_type, namespace=None, versions=None):
    """用訊息型別查版本號再組主題名稱。msg_type 例如 'VehicleStatus'。"""
    table = VERSIONED_TYPES_V117 if versions is None else versions
    return ros_topic(base, table.get(msg_type, 0), namespace)


def split_versioned(name):
    """反過來拆：'/fmu/out/vehicle_status_v1' -> ('/fmu/out/vehicle_status', 1)。
    沒有 _v<數字> 結尾的當成版本 0。"""
    head, sep, tail = name.rpartition('_v')
    if sep and tail.isdigit() and head:
        return head, int(tail)
    return name, 0


def namespace_for(instance=0, ns_idx=-1, explicit=None):
    """PX4 會用的命名空間，照 v1.17.0 的優先順序：
    1. 啟動時給 -n（SITL 的 rcS 在 instance > 0 時給 px4_<instance>，
       或用環境變數 PX4_UXRCE_DDS_NS 覆寫）
    2. 沒給 -n 時看 UXRCE_DDS_NS_IDX：0～9999 -> 'uav_<idx>'
    3. 都沒有 -> 空字串（主題就是 /fmu/...）
    explicit=None 表示沒給 -n；instance 只模擬 SITL rcS 的行為。"""
    if explicit is not None:
        return explicit
    if instance:
        return f'px4_{instance}'
    if 0 <= ns_idx <= 9999:
        return f'uav_{ns_idx}'
    return ''


# ---------------------------------------------------------------------------
# 2. UXRCE_DDS_AG_IP：PX4 沒有字串參數，IP 用 int32 存
# ---------------------------------------------------------------------------

def ip_to_param(ip):
    """'192.168.1.2' -> -1062731518（照有號 32 位元存）。"""
    parts = [int(p) for p in ip.split('.')]
    if len(parts) != 4 or any(not 0 <= p <= 255 for p in parts):
        raise ValueError(f'不是 IPv4 位址：{ip}')
    value = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3]
    return value - (1 << 32) if value >= (1 << 31) else value


def param_to_ip(value):
    """-1062731518 -> '192.168.1.2'，和 uxrce_dds_client.cpp 的拆法一樣。"""
    v = value & 0xFFFFFFFF
    return '.'.join(str((v >> s) & 0xFF) for s in (24, 16, 8, 0))


# ---------------------------------------------------------------------------
# 3. 座標系：ROS 用 ENU / FLU，PX4 的 px4_msgs 用 NED / FRD
# ---------------------------------------------------------------------------

def enu_to_ned(v):
    """世界座標向量 ENU(東, 北, 上) -> NED(北, 東, 下)。反過來也是同一個公式。"""
    x, y, z = v
    return (y, x, -z)


ned_to_enu = enu_to_ned


def flu_to_frd(v):
    """機身座標向量 FLU(前, 左, 上) -> FRD(前, 右, 下)。反過來也一樣。"""
    x, y, z = v
    return (x, -y, -z)


frd_to_flu = flu_to_frd


def yaw_enu_to_ned(yaw_enu):
    """ROS 的偏航（從東邊逆時針）-> PX4 的偏航（從北邊順時針），結果在 -pi..pi。"""
    return wrap_pi(math.pi / 2 - yaw_enu)


yaw_ned_to_enu = yaw_enu_to_ned


def wrap_pi(a):
    a = math.fmod(a + math.pi, 2 * math.pi)
    if a < 0:
        a += 2 * math.pi
    return a - math.pi


def q_mul(a, b):
    """四元數相乘，格式 (w, x, y, z)，和 px4_msgs 的 q[4] 順序一樣。"""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


_H = math.sqrt(0.5)
Q_NED_FROM_ENU = (0.0, _H, _H, 0.0)   # 把 ENU 向量轉成 NED 的旋轉（繞 x=y 軸轉 180 度）
Q_FLU_FROM_FRD = (0.0, 1.0, 0.0, 0.0)  # 把 FRD 向量轉成 FLU 的旋轉（繞前方轉 180 度）


def q_enu_flu_to_ned_frd(q):
    """ROS 的姿態（機身 FLU 相對於 ENU）-> PX4 的姿態（機身 FRD 相對於 NED）。
    q_ned_frd = q_ned_from_enu * q_enu_flu * q_flu_from_frd。這個公式自己是對稱的，
    反方向（NED/FRD -> ENU/FLU）也用同一個函式。"""
    return q_normalize(q_mul(q_mul(Q_NED_FROM_ENU, q), Q_FLU_FROM_FRD))


q_ned_frd_to_enu_flu = q_enu_flu_to_ned_frd


def q_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    return q if q[0] >= 0 else tuple(-c for c in q)   # 統一 w >= 0，方便比較


def q_from_yaw(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def q_rotate(q, v):
    """用四元數旋轉向量（給測試用）。"""
    w, x, y, z = q_mul(q_mul(q, (0.0, *v)), (q[0], -q[1], -q[2], -q[3]))
    return (x, y, z)


# ---------------------------------------------------------------------------
# 4. 時間戳：PX4 開機時間 vs. Agent 那台電腦的時間
# ---------------------------------------------------------------------------

def px4_to_agent_us(px4_us, offset_us):
    """PX4 送出 /fmu/out/... 時，timestamp 與 timestamp_sample 會加上 offset。
    offset = Agent 時間 - PX4 時間（UXRCE_DDS_SYNCT=1 時才有，否則是 0）。"""
    return px4_us + offset_us


def agent_to_px4_us(agent_us, offset_us, px4_now_us):
    """PX4 收到 /fmu/in/... 時的換算：0 -> 收到當下的 PX4 時間；
    其他 -> 減掉 offset，而且不能比現在還晚。"""
    if agent_us == 0:
        return px4_now_us
    return min(agent_us - offset_us, px4_now_us)


def ros_now_us(nanoseconds):
    """rclpy 的 self.get_clock().now().nanoseconds -> px4_msgs 用的微秒。"""
    return nanoseconds // 1000


# ---------------------------------------------------------------------------
# 5. 模式：同一個模式在 MAVLink 和 px4_msgs 裡的三種寫法
# ---------------------------------------------------------------------------

# name: (VehicleStatus.nav_state, main_mode, sub_mode)
MODES = {
    'MANUAL':     (0, 1, 0),
    'ALTCTL':     (1, 2, 0),
    'POSCTL':     (2, 3, 0),
    'MISSION':    (3, 4, 4),
    'HOLD':       (4, 4, 3),   # QGC 叫 Hold，PX4 內部叫 AUTO_LOITER
    'RTL':        (5, 4, 5),
    'ACRO':       (10, 5, 0),
    'OFFBOARD':   (14, 6, 0),
    'STABILIZED': (15, 7, 0),
    'TAKEOFF':    (17, 4, 2),
    'LAND':       (18, 4, 6),
}
for _i in range(8):          # ROS 2 外部模式 EXTERNAL1..8：nav_state 23..30，AUTO 底下的 11..18
    MODES[f'EXTERNAL{_i + 1}'] = (23 + _i, 4, 11 + _i)


def set_mode_params(name):
    """MAV_CMD_DO_SET_MODE / VehicleCommand(176) 的 param1..param3。
    param1 = 1 表示用 PX4 自訂模式（MAV_MODE_FLAG_CUSTOM_MODE_ENABLED）。"""
    _, main, sub = MODES[name]
    return (1.0, float(main), float(sub))


def heartbeat_custom_mode(name):
    """HEARTBEAT.custom_mode 的值：main_mode 在第 3 個位元組、sub_mode 在第 4 個。"""
    _, main, sub = MODES[name]
    return (sub << 24) | (main << 16)


def mode_from_custom(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    for name, (_, m, s) in MODES.items():
        if m == main and (s == sub or (m != 4 and s == 0)):
            return name
    return f'main={main} sub={sub}'


def mode_from_nav_state(nav_state):
    for name, (ns, _, _) in MODES.items():
        if ns == nav_state:
            return name
    return f'nav_state={nav_state}'
