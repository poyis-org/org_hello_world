import time
from collections import Counter
from pymavlink import mavutil

M = mavutil.mavlink


def wait_ack(cmd, timeout=1.0):
    '''等對應這個指令的 COMMAND_ACK，回傳 result；沒等到回 None。'''
    deadline = time.time() + timeout
    while time.time() < deadline:
        ack = master.recv_match(type='COMMAND_ACK', blocking=True,
                                timeout=max(0, deadline - time.time()))
        if ack and ack.command == cmd:
            return ack.result
    return None


def send_cmd(cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        cmd, 0, p1, p2, p3, p4, p5, p6, p7)


def measure(seconds=5.0):
    '''數 seconds 秒內，飛控送來的每種訊息各幾則，換算成 Hz。'''
    counts = Counter()
    end = time.time() + seconds
    while time.time() < end:
        msg = master.recv_match(blocking=True, timeout=0.1)
        if msg and msg.get_srcSystem() == master.target_system:
            counts[msg.get_type()] += 1
    return {name: n / seconds for name, n in counts.items()}


def set_rate(msg_id, hz):
    '''hz > 0：設成這個頻率；hz == 0：關掉；hz is None：回到模式預設。'''
    if hz is None:
        interval = 0                   # 0：回到預設
    elif hz == 0:
        interval = -1                  # -1：關掉
    else:
        interval = 1_000_000 / hz      # Hz 換成微秒
    for _ in range(3):                 # 沒收到 ACK 就重送
        send_cmd(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, interval)
        result = wait_ack(M.MAV_CMD_SET_MESSAGE_INTERVAL)
        if result is not None:
            return result
    return None


def request_once(msg_id, msg_type, param2=0, timeout=2.0):
    '''用 REQUEST_MESSAGE 要一則訊息。ACK 和訊息兩種都要收，
    因為 recv_match 會把不符合 type 的訊息丟掉，先到的那則不能漏。'''
    send_cmd(M.MAV_CMD_REQUEST_MESSAGE, msg_id, param2)
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type=['COMMAND_ACK', msg_type], blocking=True,
                                timeout=max(0, deadline - time.time()))
        if msg is None:
            break
        if msg.get_type() == 'COMMAND_ACK':
            if msg.command == M.MAV_CMD_REQUEST_MESSAGE and \
                    msg.result != M.MAV_RESULT_ACCEPTED:
                print('  REQUEST_MESSAGE 被拒，result =', msg.result)
                return None
        else:
            return msg
    return None


def get_interval(msg_id):
    '''問飛控：這則訊息現在的間隔是多少微秒？'''
    reply = request_once(M.MAVLINK_MSG_ID_MESSAGE_INTERVAL, 'MESSAGE_INTERVAL',
                         param2=msg_id)
    return reply.interval_us if reply else None


# 1. 連線
master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=191)
master.wait_heartbeat()
print(f'連上飛控：system {master.target_system}, component {master.target_component}')

ATT = M.MAVLINK_MSG_ID_ATTITUDE        # 30

# 2. 先量一次：這條連線預設在送什麼
rates = measure()
for name, hz in sorted(rates.items(), key=lambda kv: -kv[1]):
    print(f'  {name:28s} {hz:6.1f} Hz')

# 3. 把 ATTITUDE 調到 50 Hz
print('設定結果：', set_rate(ATT, 50))            # 0 = MAV_RESULT_ACCEPTED
print('飛控說現在的間隔：', get_interval(ATT), 'µs')
print('實際量到：', round(measure().get('ATTITUDE', 0), 1), 'Hz')

# 4. 只要一次：飛控的版本
ver = request_once(M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 'AUTOPILOT_VERSION')
if ver:
    v = ver.flight_sw_version
    print(f'PX4 版本：{v >> 24 & 0xff}.{v >> 16 & 0xff}.{v >> 8 & 0xff}')

# 5. 改回模式預設
print('改回預設：', set_rate(ATT, None))
print('飛控說現在的間隔：', get_interval(ATT), 'µs')
