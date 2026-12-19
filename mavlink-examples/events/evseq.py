"""evseq.py：事件介面的接收端序號邏輯（不需要 pymavlink）。

照 mavlink.io「Events Interface」的接收端規則：
- 每個 (系統編號, 元件編號) 各自記最新序號
- EVENT 剛好是下一號就處理；比較舊就當重複丟掉；跳號就補要中間缺的
- CURRENT_EVENT_SEQUENCE 比手上新，表示最後幾則掉了，也要補
- 帶 RESET 旗標就整個重來
- RESPONSE_EVENT_ERROR 表示對方已經丟掉，比 sequence_oldest_available 舊的都算遺失
- 補要的請求一次一號，100 ms 沒回就重送

我自己的選擇（libevents 怎麼排序我沒有讀到）：跳號後收到的新事件立刻交出去，補回來的舊事件晚一點才交，
標成 'late'。顯示用沒問題；如果你要嚴格照順序處理（例如健康報告），要自己先暫存。
"""

RESET_FLAG = 1          # MAV_EVENT_CURRENT_SEQUENCE_FLAGS_RESET


def newer(a, b):
    """a 是否比 b 新（16 位元、會繞回）。"""
    d = (a - b) & 0xFFFF
    return 0 < d < 0x8000


class _Source:
    def __init__(self, seq):
        self.latest = seq          # 已經看過的最新序號
        self.missing = []          # 還在等的序號，舊的在前
        self.last_request = None   # 上次送 REQUEST_EVENT 的時間
        self.tries = 0             # 目前這一號已經要了幾次
        self.last_time_ms = None   # 上一則 EVENT 的 event_time_boot_ms


class EventReceiver:
    def __init__(self, send_request, retry_s=0.1, max_tries=5, reboot_jump_ms=1000):
        self.send_request = send_request   # send_request(src, first, last)
        self.retry_s = retry_s
        self.max_tries = max_tries
        self.reboot_jump_ms = reboot_jump_ms
        self.sources = {}
        self.lost = 0
        self.requests = 0

    # ---- 內部 ----
    def _add_missing(self, st, first, last_inclusive):
        s = first
        while True:
            st.missing.append(s)
            if s == last_inclusive:
                break
            s = (s + 1) & 0xFFFF

    def _request_next(self, src, st, now):
        if not st.missing:
            st.last_request = None
            st.tries = 0
            return
        s = st.missing[0]
        self.send_request(src, s, s)
        self.requests += 1
        st.last_request = now
        st.tries += 1

    # ---- 收到訊息 ----
    def on_event(self, src, seq, now, time_boot_ms=None):
        """回傳 'new'、'late'（補回來的）或 'dup'。"""
        st = self.sources.get(src)
        if st is not None and time_boot_ms is not None and st.last_time_ms is not None \
                and time_boot_ms + self.reboot_jump_ms < st.last_time_ms:
            st = None                      # 時間大幅倒退：對方大概重開機了，RESET 旗標可能掉了
        if st is None:
            st = self.sources[src] = _Source(seq)
            st.last_time_ms = time_boot_ms
            return 'new'
        if time_boot_ms is not None:
            st.last_time_ms = time_boot_ms

        if seq in st.missing:
            was_head = st.missing[0] == seq
            st.missing.remove(seq)
            if was_head:
                st.tries = 0
                self._request_next(src, st, now)
            return 'late'
        expected = (st.latest + 1) & 0xFFFF
        if seq == expected:
            st.latest = seq
            return 'new'
        if newer(seq, st.latest):
            idle = not st.missing
            self._add_missing(st, expected, (seq - 1) & 0xFFFF)
            st.latest = seq
            if idle:
                self._request_next(src, st, now)
            return 'new'
        return 'dup'

    def on_current_sequence(self, src, seq, flags, now):
        st = self.sources.get(src)
        if st is None or flags & RESET_FLAG:
            self.sources[src] = _Source(seq)
            return
        if newer(seq, st.latest):
            idle = not st.missing
            self._add_missing(st, (st.latest + 1) & 0xFFFF, seq)
            st.latest = seq
            if idle:
                self._request_next(src, st, now)

    def on_error(self, src, seq, oldest_available, now):
        """對方說 seq 已經沒了：比 oldest_available 舊的全部算遺失。"""
        st = self.sources.get(src)
        if st is None:
            return
        keep = [s for s in st.missing if not newer(oldest_available, s)]
        self.lost += len(st.missing) - len(keep)
        st.missing = keep
        st.tries = 0
        self._request_next(src, st, now)

    def tick(self, now):
        """定時呼叫：逾時就重送，要太多次就放棄那一號。"""
        for src, st in self.sources.items():
            if not st.missing or st.last_request is None:
                continue
            if now - st.last_request < self.retry_s:
                continue
            if st.tries >= self.max_tries:
                st.missing.pop(0)
                self.lost += 1
                st.tries = 0
            self._request_next(src, st, now)
