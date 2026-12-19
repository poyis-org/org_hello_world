import signal
import statistics
import time
from collections import defaultdict, deque
from pymavlink import mavutil

M = mavutil.mavlink


class StreamManager:
    '''管一條連線上「我要的訊息頻率」：設定、確認、量測、重開機後重設、結束時還原。'''

    def __init__(self, url, wanted):
        # wanted：{訊息名稱: Hz}，0 表示關掉
        ids = {name: getattr(M, 'MAVLINK_MSG_ID_' + name) for name in wanted}
        self.wanted = {ids[name]: hz for name, hz in wanted.items()}
        self.names = {msg_id: name for name, msg_id in ids.items()}
        self.original = {}                       # 改之前的間隔，結束時還原用
        self.acks = {}                           # command -> 最新的 COMMAND_ACK
        self.intervals = {}                      # msg_id -> 最新的 MESSAGE_INTERVAL
        self.stamps = defaultdict(lambda: deque(maxlen=200))  # 訊息名稱 -> 時間戳（毫秒）
        self.last_boot_ms = None
        self.last_heartbeat = time.monotonic()
        self.reboot_seen = False

        self.master = mavutil.mavlink_connection(
            url, source_system=255, source_component=191)
        self.master.wait_heartbeat()
        self.sys = self.master.target_system
        self.comp = self.master.target_component

    # ---- 收訊息：只有這一個地方呼叫 recv_match，什麼都不會被丟掉 ----
    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = self.master.recv_match(blocking=True, timeout=0.05)
            if msg is None or msg.get_srcSystem() != self.sys:
                continue
            kind = msg.get_type()
            if kind == 'COMMAND_ACK':
                self.acks[msg.command] = msg
            elif kind == 'MESSAGE_INTERVAL':
                self.intervals[msg.message_id] = msg.interval_us
            elif kind == 'HEARTBEAT':
                if msg.get_srcComponent() == self.comp:
                    if time.monotonic() - self.last_heartbeat > 3.0:
                        self.reboot_seen = True      # 心跳斷了一陣子
                    self.last_heartbeat = time.monotonic()
            boot_ms = getattr(msg, 'time_boot_ms', None)
            if boot_ms is not None:
                if self.last_boot_ms is not None and boot_ms + 5000 < self.last_boot_ms:
                    self.reboot_seen = True          # 開機時間倒退了
                self.last_boot_ms = boot_ms
                self.stamps[kind].append(boot_ms)
            elif kind in self.names.values() and hasattr(msg, 'time_usec'):
                # HIGHRES_IMU 這類訊息只有 time_usec（微秒），換成毫秒
                self.stamps[kind].append(msg.time_usec / 1000)

    def command(self, cmd, p1=0, p2=0, timeout=1.0, tries=3):
        '''送 COMMAND_LONG，等 ACK；沒等到就重送，confirmation 每次加 1。'''
        for confirmation in range(tries):
            self.acks.pop(cmd, None)
            self.master.mav.command_long_send(
                self.sys, self.comp, cmd, confirmation, p1, p2, 0, 0, 0, 0, 0)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                self.pump(0.05)
                if cmd in self.acks:
                    return self.acks[cmd].result
        return None

    # ---- 查、設 ----
    def get_interval(self, msg_id):
        self.intervals.pop(msg_id, None)
        self.command(M.MAV_CMD_REQUEST_MESSAGE,
                     M.MAVLINK_MSG_ID_MESSAGE_INTERVAL, msg_id)
        end = time.monotonic() + 1.0             # ACK 和 MESSAGE_INTERVAL 誰先到都行
        while msg_id not in self.intervals and time.monotonic() < end:
            self.pump(0.05)
        return self.intervals.get(msg_id)

    def set_interval_us(self, msg_id, interval_us):
        return self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, interval_us)

    @staticmethod
    def hz_to_us(hz):
        return -1 if hz == 0 else 1_000_000 / hz

    def apply(self):
        for msg_id, hz in self.wanted.items():
            if msg_id not in self.original:
                self.original[msg_id] = self.get_interval(msg_id)
            result = self.set_interval_us(msg_id, self.hz_to_us(hz))
            now = self.get_interval(msg_id)
            print(f'{self.names[msg_id]:24s} 要 {hz:5.1f} Hz  ACK={result}  '
                  f'飛控回報間隔={now} µs')

    def restore(self):
        for msg_id, before in self.original.items():
            # 查不到原值（None）或原值是 0（不提供），就回到模式預設
            target = before if before not in (None, 0) else 0
            result = self.set_interval_us(msg_id, target)
            print(f'還原 {self.names[msg_id]} -> {target} µs  ACK={result}')

    # ---- 量測：用飛控自己的時間戳，不受網路排隊影響 ----
    def report(self):
        for msg_id in self.wanted:
            name = self.names[msg_id]
            ts = list(self.stamps[name])
            gaps = [b - a for a, b in zip(ts, ts[1:]) if b > a]
            if len(gaps) < 5:
                note = '已關掉' if self.wanted[msg_id] == 0 else '樣本不夠'
                print(f'  {name:24s} {note}')
                continue
            mean = statistics.mean(gaps)
            print(f'  {name:24s} {1000 / mean:6.1f} Hz  '
                  f'平均間隔 {mean:5.1f} ms  抖動(標準差) {statistics.pstdev(gaps):4.1f} ms  '
                  f'最長 {max(gaps):.0f} ms')

    def run(self, report_every=5.0):
        self.apply()
        stop = []
        signal.signal(signal.SIGINT, lambda *_: stop.append(True))
        try:
            while not stop:
                self.pump(report_every)
                if self.reboot_seen:
                    print('偵測到飛控重開機，重新設定')
                    self.reboot_seen = False
                    self.stamps.clear()
                    self.pump(2.0)               # 等飛控穩定
                    self.apply()
                else:
                    self.report()
        finally:
            self.restore()


if __name__ == '__main__':
    StreamManager('udpin:0.0.0.0:14540', {
        'ATTITUDE': 50,
        'LOCAL_POSITION_NED': 30,
        'HIGHRES_IMU': 100,
        'VFR_HUD': 0,          # 這條連線用不到，關掉
    }).run()
