#!/usr/bin/env python3
"""時間同步的純計算：TIMESYNC 偏差估計、時間換算、日誌對齊。不需要 pymavlink 或 ROS 2。

演算法照 PX4 v1.17.0 的 src/lib/timesync/Timesync.cpp（MAVROS 2.17.0 的 sys_time 外掛也是同一套）：
- 一次來回算一個樣本：offset = (送出時間 + 收到回覆時間) / 2 - 對方回的時間
- 來回時間 (RTT) 超過 10 ms 的樣本不用
- 雙指數平滑，增益從 0.05 慢慢降到 0.003，500 個樣本後才算「收斂」
- 收斂後，樣本離估計值超過上限（PX4 100 ms）連續超過 10 次，就當成對方時鐘跳了，整個重來

本檔所有 offset 的正負都寫成「這一端的時間 - 對方的時間」，跟 PX4 timesync_status.estimated_offset 一樣。
"""
import bisect
import math

# ---------------------------------------------------------------------------
# 1. 一次 TIMESYNC 來回
# ---------------------------------------------------------------------------


def timesync_sample(ts1_ns, tc1_ns, now_ns):
    """我們送 TIMESYNC(tc1=0, ts1=我們的時間)，對方回 TIMESYNC(tc1=對方的時間, ts1=原樣)。
    now_ns 是我們收到回覆的時間。回傳 (offset_ns, rtt_ns)，offset = 我們的時間 - 對方的時間。
    公式和 PX4 Timesync::update 一樣，前提是去程、回程花的時間差不多。"""
    rtt_ns = now_ns - ts1_ns
    offset_ns = (ts1_ns + now_ns - 2 * tc1_ns) // 2
    return offset_ns, rtt_ns


# ---------------------------------------------------------------------------
# 2. 平滑濾波器（照 PX4 Timesync 寫，單位微秒）
# ---------------------------------------------------------------------------


class TimesyncFilter:
    def __init__(self, max_rtt_us=10_000, max_deviation_us=100_000, convergence_window=500,
                 max_consecutive_high_deviation=10, alpha=(0.05, 0.003), beta=(0.05, 0.003)):
        self.max_rtt_us = max_rtt_us
        self.max_deviation_us = max_deviation_us
        self.window = convergence_window
        self.max_cons_dev = max_consecutive_high_deviation
        self.alpha_initial, self.alpha_final = alpha
        self.beta_initial, self.beta_final = beta
        self.resets = 0            # 因為對方時鐘跳動而整個重來的次數
        self.reset()

    def reset(self):
        self.sequence = 0          # 用進濾波器的樣本數
        self.offset_us = 0.0
        self.skew = 0.0
        self.high_dev = 0
        self.high_rtt = 0

    @property
    def converged(self):
        return self.sequence >= self.window

    def add(self, offset_us, rtt_us):
        """餵一個樣本，回傳這個樣本有沒有被用到（'used'、'rtt'、'deviation'、'reset'）。"""
        if rtt_us >= self.max_rtt_us:
            self.high_rtt += 1
            return 'rtt'
        deviation = abs(self.offset_us - offset_us)
        if self.converged and deviation > self.max_deviation_us:
            self.high_dev += 1
            if self.high_dev > self.max_cons_dev:     # PX4 寫的是 >，所以第 11 次才重置
                self.reset()
                self.resets += 1
                return 'reset'
            return 'deviation'
        if self.converged:
            a, b = self.alpha_final, self.beta_final
        else:
            progress = self.sequence / self.window
            p = 1.0 - math.exp(0.5 * (1.0 - 1.0 / (1.0 - progress)))
            a = p * self.alpha_final + (1.0 - p) * self.alpha_initial
            b = p * self.beta_final + (1.0 - p) * self.beta_initial
        prev = self.offset_us
        if self.sequence == 0:
            self.offset_us = float(offset_us)
        else:
            self.offset_us = a * offset_us + (1.0 - a) * (self.offset_us + self.skew)
            self.skew = b * (self.offset_us - prev) + (1.0 - b) * self.skew
        self.sequence += 1
        self.high_dev = 0
        self.high_rtt = 0
        return 'used'

    def sync_stamp(self, remote_us):
        """PX4 的做法：收斂了才把對方的時間換成本地時間，否則回 None（PX4 會改用「收到的時間」）。"""
        if not self.converged:
            return None
        return int(remote_us + self.offset_us)


# ---------------------------------------------------------------------------
# 3. 換算
# ---------------------------------------------------------------------------


def px4_to_local_us(px4_us, offset_us):
    """PX4 開機時間（MAVLink 的 time_boot_ms*1000、time_usec）-> 機上電腦的時間。
    offset_us = 機上電腦 - PX4（機上電腦自己估的 offset）。"""
    return px4_us + offset_us


def local_to_px4_us(local_us, offset_us):
    return local_us - offset_us


def companion_to_px4_us(companion_us, estimated_offset_us):
    """用 PX4 的 timesync_status.estimated_offset（= PX4 - 機上電腦）把機上電腦的時間換成 PX4 開機時間。
    /fmu/out/... 的 timestamp 已經是機上電腦的時間（UXRCE_DDS_SYNCT=1），用這個換回 PX4 時間。"""
    return companion_us + estimated_offset_us


def px4_to_companion_us(px4_us, estimated_offset_us):
    return px4_us - estimated_offset_us


def offset_from_system_time(time_unix_usec, time_boot_ms):
    """SYSTEM_TIME 帶的兩個時間相減 = 飛控 UTC - 飛控開機時間（微秒）。
    機上電腦用 UTC 當時鐘時，這就是粗略的「機上電腦 - PX4」：解析度 1 ms，
    而且要飛控自己的 UTC 是對的（GPS、SYSTEM_TIME 或 Agent 設過）才有意義。"""
    return time_unix_usec - time_boot_ms * 1000


def is_unix_us(t_us):
    """MAVLink 的 time_usec 可能是開機時間也可能是 UNIX 時間，規格說看大小分辨。
    PX4 送的都是開機時間；這裡用 2001-01-01 當分界（PX4 SYSTEM_TIME 也是用這個日期判斷時鐘有沒有設）。"""
    return t_us > 978_307_200_000_000


# ---------------------------------------------------------------------------
# 4. 日誌對齊：用 ULog 裡記下來的 timesync_status
# ---------------------------------------------------------------------------


class OffsetTrack:
    """PX4 每秒在 ULog 記一次 timesync_status（以 PX4 時間為索引）。
    把它當成一條隨時間慢慢變的 offset 曲線，任何時刻都可以內插出 offset。"""

    def __init__(self, px4_times_us, offsets_us):
        pairs = sorted(zip(px4_times_us, offsets_us))
        if not pairs:
            raise ValueError('沒有 timesync_status 資料')
        self.t = [p[0] for p in pairs]
        self.o = [p[1] for p in pairs]

    def at_px4(self, px4_us):
        i = bisect.bisect_left(self.t, px4_us)
        if i <= 0:
            return self.o[0]
        if i >= len(self.t):
            return self.o[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        o0, o1 = self.o[i - 1], self.o[i]
        return o0 + (o1 - o0) * (px4_us - t0) / (t1 - t0)

    def companion_to_px4(self, companion_us, iterations=2):
        """索引是 PX4 時間，手上是機上電腦時間：先用最近的 offset 換一次，再用換出來的時間查一次。"""
        px4 = companion_us + self.o[len(self.o) // 2]
        for _ in range(iterations):
            px4 = companion_us + self.at_px4(px4)
        return px4


def pick_timesync_instance(instances):
    """ULog 裡 timesync_status 可能有好幾個實例（MAVLink 一個、DDS 一個）。
    instances: [(multi_id, source_protocol, 筆數)]。挑筆數最多的那個；同樣多就挑 DDS（source 2）。"""
    if not instances:
        return None
    return max(instances, key=lambda x: (x[2], x[1] == 2))[0]


def interp(xs, ys, x):
    """線性內插，xs 要遞增；超出範圍就回最近的值。"""
    i = bisect.bisect_left(xs, x)
    if i <= 0:
        return ys[0]
    if i >= len(xs):
        return ys[-1]
    x0, x1 = xs[i - 1], xs[i]
    return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - x0) / (x1 - x0)


def percentile(values, q):
    v = sorted(values)
    if not v:
        return float('nan')
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)
