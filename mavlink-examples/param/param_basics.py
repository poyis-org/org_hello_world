import struct
import time
from pymavlink import mavutil

M = mavutil.mavlink


def decode(msg):
    '''依 param_type 把 param_value 解成真正的值（PX4 用逐位元組編碼）。'''
    if msg.param_type == M.MAV_PARAM_TYPE_INT32:
        return struct.unpack('<i', struct.pack('<f', msg.param_value))[0]
    return msg.param_value


def encode(value, param_type):
    '''把要寫的值包成 param_value 那個 float。'''
    if param_type == M.MAV_PARAM_TYPE_INT32:
        return struct.unpack('<f', struct.pack('<i', int(value)))[0]
    return float(value)


def name_of(msg):
    '''取出參數名字。新版 pymavlink 給 str，舊版可能給 bytes。'''
    pid = msg.param_id
    if isinstance(pid, bytes):
        pid = pid.decode('ascii', 'ignore')
    return pid.rstrip('\x00')


def wait_value(name, timeout):
    '''等名字對得上的 PARAM_VALUE。'''
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type='PARAM_VALUE', blocking=True,
                                timeout=max(0, deadline - time.time()))
        if msg and name_of(msg) == name:
            return msg
    return None


def read_param(name, retries=3, timeout=1.0):
    for _ in range(retries + 1):
        master.mav.param_request_read_send(
            master.target_system, master.target_component,
            name.encode('ascii'), -1)          # -1：用名字找
        msg = wait_value(name, timeout)
        if msg:
            return msg
    return None


def read_all(idle_timeout=2.0):
    master.mav.param_request_list_send(
        master.target_system, master.target_component)
    params, count = {}, None
    while True:
        msg = master.recv_match(type='PARAM_VALUE', blocking=True,
                                timeout=idle_timeout)
        if msg is None:
            break                              # 安靜一陣子，當作傳完了
        name = name_of(msg)
        if name == '_HASH_CHECK':
            continue                           # PX4 給快取用的雜湊，深入篇講
        count = msg.param_count
        params[name] = decode(msg)
        if len(params) >= count:
            break
    return params, count


def set_param(name, value, retries=3, timeout=1.0):
    current = read_param(name)
    if current is None:
        raise SystemExit(f'{name}：讀不到，名字打錯了嗎？')
    ptype = current.param_type                 # 用飛控回報的型別來寫
    for _ in range(retries + 1):
        master.mav.param_set_send(
            master.target_system, master.target_component,
            name.encode('ascii'), encode(value, ptype), ptype)
        msg = wait_value(name, timeout)
        if msg:
            return decode(msg)                 # 飛控唸回來的值
    return None


# 1. 連線
master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=191)
master.wait_heartbeat()
print(f'連上飛控：system {master.target_system}, component {master.target_component}')

# 2. 讀一個小數參數：最大水平速度（m/s）
msg = read_param('MPC_XY_VEL_MAX')
original = decode(msg)
print('MPC_XY_VEL_MAX =', original)

# 3. 讀一個整數參數：斷線時要做什麼
msg = read_param('NAV_DLL_ACT')
print('NAV_DLL_ACT =', decode(msg), '| param_value 原樣：', msg.param_value)

# 4. 下載全部
params, count = read_all()
print(f'收到 {len(params)} 個，飛控說總共 {count} 個')

# 5. 改一個，看唸回來的值對不對
for target in (8.0, original):
    got = set_param('MPC_XY_VEL_MAX', target)
    if got is None:
        print(f'寫 {target}：一直沒收到 PARAM_VALUE')
    elif abs(got - target) > 1e-4:
        print(f'寫 {target}：被拒或被調整，飛控說現在是 {got}')
    else:
        print(f'寫 {target}：成功')
