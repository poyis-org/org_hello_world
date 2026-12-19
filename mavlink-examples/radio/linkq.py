"""鏈路品質的純計算部分：不依賴 pymavlink，可以單獨測試。

link_adapt.py 和 link_sim.py 都從這裡 import。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

SIK_SYSID = 51    # SiK 電台送 RADIO_STATUS 用的系統編號，ASCII '3'
SIK_COMPID = 68   # 元件編號，ASCII 'D'

GOOD, FAIR, POOR = 0, 1, 2
LEVEL_NAMES = {GOOD: "GOOD", FAIR: "FAIR", POOR: "POOR"}


# ---------- 單位換算 ----------

def sik_rssi_to_dbm(raw: int) -> float:
    """SiK（Si1000 晶片）RSSI 原始值換成 dBm 的近似公式。"""
    return raw / 1.9 - 127.0


def fade_margin_db(rssi_raw: int, noise_raw: int) -> float:
    """衰落餘量：訊號比背景雜訊高幾 dB。兩個原始值同單位，相減後除以 1.9。"""
    return (rssi_raw - noise_raw) / 1.9


def range_factor(margin_db: float) -> float:
    """餘量換成「距離還能放大幾倍」。自由空間裡距離加倍損耗多 6 dB。"""
    return 10 ** (margin_db / 20.0)


def fspl_db(distance_m: float, freq_mhz: float) -> float:
    """自由空間路徑損耗（dB）。"""
    return 20 * math.log10(distance_m / 1000.0) + 20 * math.log10(freq_mhz) + 32.44


def delta16(new: int, old: int) -> int:
    """uint16 計數器（例如 rxerrors、fixed）兩次讀值的差，處理繞回。"""
    return (new - old) & 0xFFFF


# ---------- 用 MAVLink 序號算丟包 ----------

@dataclass
class SeqLossTracker:
    """每個 (sysid, compid) 各自追蹤序號，統計一段時間內收到與漏掉的封包數。

    序號是 0–255 循環。跳號視為中間的封包遺失；往回跳一點（重複或亂序）不算遺失。
    """
    reorder_window: int = 56          # 往回跳 1..56 當成重複/亂序
    last: dict = field(default_factory=dict)
    received: int = 0
    lost: int = 0

    def update(self, src: tuple, seq: int) -> int:
        """餵一個封包，回傳這次判定遺失幾個。"""
        self.received += 1
        prev = self.last.get(src)
        if prev is None:
            self.last[src] = seq
            return 0
        gap = (seq - prev - 1) & 0xFF
        if gap >= 256 - self.reorder_window - 1:
            # seq 落在 prev 之前（或等於 prev）：重複或亂序，不動基準
            return 0
        self.last[src] = seq
        self.lost += gap
        return gap

    def window(self) -> tuple[int, int, float]:
        """取出這段時間的 (收到, 遺失, 遺失率) 並歸零，基準序號保留。"""
        r, l = self.received, self.lost
        self.received = self.lost = 0
        total = r + l
        return r, l, (l / total if total else 0.0)


# ---------- 品質等級（含遲滯） ----------

def classify(margin_db: float | None, loss: float, txbuf: int | None) -> int:
    """單次量測的等級。沒有電台資料時 margin_db、txbuf 給 None，只看丟包。"""
    if (margin_db is not None and margin_db < 6) or loss > 0.15 or (txbuf is not None and txbuf < 25):
        return POOR
    if (margin_db is not None and margin_db < 12) or loss > 0.05 or (txbuf is not None and txbuf < 50):
        return FAIR
    return GOOD


@dataclass
class QualityGovernor:
    """變差要連續 down_after 次才降級（一次可降到底），變好要連續 up_after 次才升一級。"""
    down_after: int = 2
    up_after: int = 5
    level: int = GOOD
    _worse: int = 0
    _better: int = 0

    def update(self, instant: int) -> bool:
        """餵一次 classify() 的結果，等級有變時回傳 True。"""
        if instant > self.level:
            self._worse += 1
            self._better = 0
            if self._worse >= self.down_after:
                self.level = instant
                self._worse = 0
                return True
        elif instant < self.level:
            self._better += 1
            self._worse = 0
            if self._better >= self.up_after:
                self.level -= 1
                self._better = 0
                return True
        else:
            self._worse = self._better = 0
        return False


# ---------- 給模擬器用：一個方向的電台緩衝區 ----------

@dataclass
class LinkQueue:
    """電台的序列緩衝區：資料進來先排隊，依空中速率送出，滿了就丟。"""
    rate_bps: float                 # 這個方向每秒送得出去幾個位元組
    capacity: int = 2048            # SiK 的緩衝區大小
    fill: float = 0.0
    dropped: int = 0

    def drain(self, dt: float) -> None:
        self.fill = max(0.0, self.fill - self.rate_bps * dt)

    def offer(self, nbytes: int) -> bool:
        """放得下就排進去回傳 True，放不下就丟掉回傳 False。"""
        if self.fill + nbytes > self.capacity:
            self.dropped += 1
            return False
        self.fill += nbytes
        return True

    def delay(self) -> float:
        """現在排進去的資料要等幾秒才送得出去。"""
        return self.fill / self.rate_bps if self.rate_bps > 0 else float("inf")

    def free_percent(self) -> int:
        return int(round(100 * (1 - self.fill / self.capacity)))


def triangle_margin(t: float, hi: float, lo: float, period: float) -> float:
    """模擬飛遠再飛回來：餘量在一個週期內從 hi 線性降到 lo 再回到 hi。"""
    phase = (t % period) / period
    k = phase * 2 if phase < 0.5 else (1 - phase) * 2
    return hi - (hi - lo) * k


def loss_probability(margin_db: float) -> float:
    """餘量 10 dB 以上幾乎不掉包，往 0 dB 掉包率急升（自訂的示意模型，不是 SiK 的實測曲線）。"""
    x = min(max((10.0 - margin_db) / 10.0, 0.0), 1.0)
    return x * x
