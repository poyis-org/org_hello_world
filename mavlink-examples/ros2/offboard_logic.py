#!/usr/bin/env python3
"""offboard_dds.py 的流程邏輯，拆出來才能不靠 ROS 2 做單元測試。

OffboardSequencer.tick() 每 100 ms 呼叫一次，回傳這一圈要做的事：
  ('setpoint', (x, y, z, yaw))          送 OffboardControlMode + TrajectorySetpoint（NED）
  ('command', command_id, params)       送 VehicleCommand
  ('log', text)                         印一行
流程：先送目標點 >= 1 秒 -> 切 Offboard -> 解鎖 -> 懸停 -> 降落。
兩個保護：
  - 演算法給的目標點太久沒更新（看門狗）-> 切 Hold，停止送目標點
  - 有人（QGC、遙控器、失效保護）把模式切走 -> 讓出控制，不再搶回來
"""
from px4ros import MODES, set_mode_params

CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
CMD_NAV_LAND = 21
ACK_ACCEPTED = 0
ACK_IN_PROGRESS = 5

OFFBOARD_NAV = MODES['OFFBOARD'][0]


class AckTracker:
    """只認自己那道指令的 ACK。PX4 的 ACK 會把 target_system/target_component
    設成指令裡的 source_system/source_component（Commander.cpp），
    所以 /fmu/out/vehicle_command_ack 上別人的 ACK 可以這樣濾掉。"""

    def __init__(self, source_system, source_component, timeout=0.5, retries=3):
        self.src_sys, self.src_comp = source_system, source_component
        self.timeout, self.retries = timeout, retries
        self.pending = None   # [command, params, sent_at, tries]
        self.result = None    # 最近一次結果：None=等待中、0=成功、其他=失敗碼

    def send(self, command, params, now):
        self.pending = [command, params, now, 1]
        self.result = None
        return ('command', command, params)

    def on_ack(self, command, result, target_system, target_component):
        if not self.pending or command != self.pending[0]:
            return False
        if (target_system, target_component) != (self.src_sys, self.src_comp):
            return False                      # 別人（例如 QGC）的 ACK
        if result == ACK_IN_PROGRESS:
            return True
        self.result = result
        self.pending = None
        return True

    def poll(self, now):
        """逾時就重送；重送用完回傳 ('give_up', command)。"""
        if not self.pending or now - self.pending[2] < self.timeout:
            return None
        if self.pending[3] >= self.retries:
            cmd = self.pending[0]
            self.pending = None
            self.result = 'timeout'
            return ('give_up', cmd)
        self.pending[2] = now
        self.pending[3] += 1
        return ('command', self.pending[0], self.pending[1])


class OffboardSequencer:
    STREAM, SWITCH, ARM, HOVER, LAND, DONE, YIELDED, ABORTED = (
        'STREAM', 'SWITCH', 'ARM', 'HOVER', 'LAND', 'DONE', 'YIELDED', 'ABORTED')

    def __init__(self, source_system=1, source_component=191, altitude=3.0,
                 hover_s=10.0, stream_s=1.2, stale_s=0.5):
        self.ack = AckTracker(source_system, source_component)
        self.target = (0.0, 0.0, -abs(altitude), 0.0)   # NED：往上 3 公尺是 z = -3
        self.hover_s, self.stream_s, self.stale_s = hover_s, stream_s, stale_s
        self.state = self.STREAM
        self.t_state = None
        self.target_time = None
        self.nav_state = None
        self.armed = False
        self.was_offboard = False

    # 外部輸入 ---------------------------------------------------------------
    def on_status(self, nav_state, armed):
        self.nav_state, self.armed = nav_state, armed
        if nav_state == OFFBOARD_NAV:
            self.was_offboard = True

    def on_ack(self, command, result, target_system, target_component):
        return self.ack.on_ack(command, result, target_system, target_component)

    def new_target(self, target, now):
        """演算法算出新目標點時呼叫；這裡的範例固定懸停點，每圈都算一次。"""
        self.target, self.target_time = target, now

    # 主迴圈 -----------------------------------------------------------------
    def _go(self, state, now):
        self.state, self.t_state = state, now
        return ('log', f'-> {state}')

    def tick(self, now):
        acts = []
        if self.t_state is None:
            self.t_state = now
        if self.state in (self.DONE, self.YIELDED, self.ABORTED):
            return acts

        retry = self.ack.poll(now)
        if retry and retry[0] == 'give_up':
            acts.append(('log', f'指令 {retry[1]} 沒有回應，放棄'))
            acts.append(self._go(self.ABORTED, now))
            return acts
        if retry:
            acts.append(retry)

        # 有人把模式切走：讓出控制
        if self.was_offboard and self.state in (self.SWITCH, self.ARM, self.HOVER) \
                and self.nav_state is not None and self.nav_state != OFFBOARD_NAV:
            acts.append(('log', f'模式被切到 nav_state={self.nav_state}，讓出控制'))
            acts.append(self._go(self.YIELDED, now))
            return acts

        # 看門狗：目標點太久沒更新
        if self.state in (self.SWITCH, self.ARM, self.HOVER) and self.target_time is not None \
                and now - self.target_time > self.stale_s:
            acts.append(('log', '目標點過期，切 Hold'))
            acts.append(self.ack.send(CMD_DO_SET_MODE, set_mode_params('HOLD'), now))
            acts.append(self._go(self.ABORTED, now))
            return acts

        if self.state in (self.STREAM, self.SWITCH, self.ARM, self.HOVER):
            acts.append(('setpoint', self.target))

        if self.state == self.STREAM and now - self.t_state >= self.stream_s:
            acts.append(self._go(self.SWITCH, now))
            acts.append(self.ack.send(CMD_DO_SET_MODE, set_mode_params('OFFBOARD'), now))
        elif self.state == self.SWITCH:
            if self.ack.result not in (None, ACK_ACCEPTED):
                acts.append(('log', f'切 Offboard 被拒，結果碼 {self.ack.result}'))
                acts.append(self._go(self.ABORTED, now))
            elif self.ack.result == ACK_ACCEPTED and self.nav_state == OFFBOARD_NAV:
                acts.append(self._go(self.ARM, now))
                acts.append(self.ack.send(CMD_ARM_DISARM, (1.0,), now))
        elif self.state == self.ARM:
            if self.ack.result not in (None, ACK_ACCEPTED):
                acts.append(('log', f'解鎖被拒，結果碼 {self.ack.result}'))
                acts.append(self._go(self.ABORTED, now))
            elif self.ack.result == ACK_ACCEPTED and self.armed:
                acts.append(self._go(self.HOVER, now))
        elif self.state == self.HOVER and now - self.t_state >= self.hover_s:
            acts.append(self._go(self.LAND, now))
            acts.append(self.ack.send(CMD_NAV_LAND, (), now))
        elif self.state == self.LAND and not self.armed:
            acts.append(self._go(self.DONE, now))
        return acts
