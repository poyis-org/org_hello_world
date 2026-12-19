import time
from pymavlink import mavutil

M = mavutil.mavlink


class CommandError(Exception):
    pass


class CommandSender:
    '''逾時重送、IN_PROGRESS 時換長逾時、只認回給自己的 ACK。'''

    def __init__(self, master, timeout=1.0, retries=3, long_timeout=30.0):
        self.master = master
        self.timeout = timeout
        self.retries = retries
        self.long_timeout = long_timeout

    def _mine(self, ack, command):
        if ack.command != command:
            return False
        # MAVLink 2 的 ACK 會寫回給誰；填 0 的舊韌體就只比 command
        me = self.master.mav
        if ack.target_system and ack.target_system != me.srcSystem:
            return False
        if ack.target_component and ack.target_component != me.srcComponent:
            return False
        return True

    def _wait(self, command, on_progress):
        '''回傳 (ack, started)；started 表示收過 IN_PROGRESS。'''
        started = False
        deadline = time.time() + self.timeout
        while time.time() < deadline:
            ack = self.master.recv_match(
                type='COMMAND_ACK', blocking=True,
                timeout=max(0.0, deadline - time.time()))
            if ack is None or not self._mine(ack, command):
                continue
            if ack.result == M.MAV_RESULT_IN_PROGRESS:
                started = True
                if on_progress:
                    on_progress(ack.progress)       # 255 表示不知道進度
                deadline = time.time() + self.long_timeout
                continue
            return ack, started
        return None, started

    def _run(self, send_once, command, on_progress):
        for attempt in range(self.retries + 1):
            send_once(attempt)
            ack, started = self._wait(command, on_progress)
            if ack:
                return ack
            if started:    # 已經開始做了，重送只會被拒
                raise CommandError(f'{command}：開始執行後等不到結果')
        raise CommandError(f'{command}：重送 {self.retries} 次仍沒回應')

    def _target(self, target):
        return target or (self.master.target_system, self.master.target_component)

    def send_long(self, command, params, target=None, on_progress=None):
        ts, tc = self._target(target)
        p = list(params) + [0.0] * (7 - len(params))
        return self._run(
            lambda n: self.master.mav.command_long_send(ts, tc, command, n, *p),
            command, on_progress)

    def send_int(self, command, frame, params, x, y, z,
                 target=None, on_progress=None):
        ts, tc = self._target(target)
        p = list(params) + [0.0] * (4 - len(params))
        return self._run(
            lambda n: self.master.mav.command_int_send(
                ts, tc, frame, command, 0, 0, *p, x, y, z),
            command, on_progress)


def result_name(ack):
    return M.enums['MAV_RESULT'][ack.result].name


master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=191)
master.wait_heartbeat()
cmd = CommandSender(master)

# 要飛控回一則 AUTOPILOT_VERSION（訊息 ID 148）
print('要訊息：', result_name(cmd.send_long(M.MAV_CMD_REQUEST_MESSAGE, [148])))

# 解鎖，順便看原因碼
ack = cmd.send_long(M.MAV_CMD_COMPONENT_ARM_DISARM, [1])
print('解鎖：', result_name(ack), '原因碼：', ack.result_param2)

# 用標準模式切到 Position hold
# 262 = MAV_CMD_DO_SET_STANDARD_MODE，1 = MAV_STANDARD_MODE_POSITION_HOLD
print('切模式：', result_name(cmd.send_long(262, [1])))

# 上鎖
print('上鎖：', result_name(cmd.send_long(M.MAV_CMD_COMPONENT_ARM_DISARM, [0])))
