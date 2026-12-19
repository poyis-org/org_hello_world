import time
from pymavlink import mavutil

M = mavutil.mavlink
NAN = float('nan')


def send_command(command, params, retries=3, timeout=1.0):
    '''送 COMMAND_LONG，等對得上的 COMMAND_ACK；沒回覆就重送。'''
    p = list(params) + [0] * (7 - len(params))
    for confirmation in range(retries + 1):
        if confirmation > 0:
            print(f'沒收到回覆，重送（confirmation = {confirmation}）')
        master.mav.command_long_send(
            master.target_system, master.target_component,
            command, confirmation, *p)
        deadline = time.time() + timeout
        while time.time() < deadline:
            ack = master.recv_match(type='COMMAND_ACK', blocking=True,
                                    timeout=max(0, deadline - time.time()))
            if ack is None or ack.command != command:
                continue                  # 逾時，或是別的指令的回覆
            if ack.result == M.MAV_RESULT_IN_PROGRESS:
                deadline = time.time() + 10   # 還在做，多等一下
                continue
            return ack.result
    return None


def check(label, result):
    if result is None:
        raise SystemExit(f'{label}：一直沒收到 COMMAND_ACK')
    name = M.enums['MAV_RESULT'][result].name
    print(f'{label}：{name}')
    if result != M.MAV_RESULT_ACCEPTED:
        raise SystemExit(f'{label}沒被接受，看 QGC 訊息列的原因')


# 1. 連線：PX4 SITL 把 MAVLink 送到本機 14540 埠，這個埠留給程式用
master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=190)
master.wait_heartbeat()
print(f'連上飛控：system {master.target_system}, component {master.target_component}')

# 2. 解鎖。剛開機還沒定位好會被暫時拒絕，等一下再試
for _ in range(15):
    result = send_command(M.MAV_CMD_COMPONENT_ARM_DISARM, [1])
    if result != M.MAV_RESULT_TEMPORARILY_REJECTED:
        break
    time.sleep(2)
check('解鎖', result)

# 3. 起飛到 10 公尺。PX4 把參數 7 當海拔，所以先算出 home 的海拔
pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
home_amsl = (pos.alt - pos.relative_alt) / 1000      # 毫米換成公尺
check('起飛', send_command(M.MAV_CMD_NAV_TAKEOFF,
                         [0, 0, 0, NAN, NAN, NAN, home_amsl + 10]))

# 4. ACCEPTED 不等於飛到了：看遙測，等它爬上去
while True:
    pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    if pos.relative_alt / 1000 > 9.5:
        break
print('已到 10 公尺，停 5 秒')
time.sleep(5)

# 5. 切到 PX4 的 Land 模式（主模式 4、子模式 6）
check('切到降落模式', send_command(
    M.MAV_CMD_DO_SET_MODE, [M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 6]))

# 6. 等落地後自動上鎖
master.motors_disarmed_wait()
print('落地上鎖，結束')
