"""PX4 參數客戶端：全抓補漏、單讀、寫入確認。2026-12-19 在 PX4 v1.17.0 SITL 驗證。"""
import struct
import time
from pymavlink import mavutil

M = mavutil.mavlink
INT_TYPES = {
    M.MAV_PARAM_TYPE_UINT8: '<B', M.MAV_PARAM_TYPE_INT8: '<b',
    M.MAV_PARAM_TYPE_UINT16: '<H', M.MAV_PARAM_TYPE_INT16: '<h',
    M.MAV_PARAM_TYPE_UINT32: '<I', M.MAV_PARAM_TYPE_INT32: '<i',
}


def f32(x):
    """把 Python float 截成 float32 會長的樣子。"""
    return struct.unpack('<f', struct.pack('<f', x))[0]


class ParamClient:
    def __init__(self, master, target_system=1, target_component=1):
        self.m = master
        self.ts = target_system
        self.tc = target_component
        self.params = {}   # name -> (value, type)
        self.count = None

    # ---- 編碼（PX4：逐位元組） ----
    @staticmethod
    def decode(raw, ptype):
        fmt = INT_TYPES.get(ptype)
        if fmt is None:
            return raw                      # REAL32
        b = struct.pack('<f', raw)          # 先還原 4 個位元組
        return struct.unpack(fmt, b[:struct.calcsize(fmt)])[0]

    @staticmethod
    def encode(value, ptype):
        fmt = INT_TYPES.get(ptype)
        if fmt is None:
            return float(value)
        b = struct.pack(fmt, int(value)).ljust(4, b'\x00')
        return struct.unpack('<f', b)[0]

    @staticmethod
    def name_of(msg):
        n = msg.param_id
        if isinstance(n, bytes):
            n = n.decode('ascii', 'ignore')
        return n.rstrip('\x00')

    # ---- 收訊息 ----
    def _recv(self, timeout):
        msg = self.m.recv_match(type='PARAM_VALUE', blocking=True,
                                timeout=timeout)
        if msg is None:
            return None
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.ts, self.tc):
            return 'other'                  # 別的元件，忽略
        return msg

    def _store(self, msg):
        name = self.name_of(msg)
        if name == '_HASH_CHECK':
            return None
        value = self.decode(msg.param_value, msg.param_type)
        self.params[name] = (value, msg.param_type)
        if self.count is not None and msg.param_count != self.count:
            print(f'param_count 變了：{self.count} -> {msg.param_count}')
        self.count = msg.param_count
        return name

    # ---- 全抓 + 補漏 ----
    def fetch_all(self, idle_timeout=1.0, retries=3):
        self.params.clear()
        self.count = None
        seen = set()
        self.m.mav.param_request_list_send(self.ts, self.tc)
        last = time.monotonic()
        while time.monotonic() - last < idle_timeout:
            msg = self._recv(0.2)
            if msg in (None, 'other'):
                continue
            last = time.monotonic()
            if self._store(msg) and msg.param_index < (self.count or 0):
                seen.add(msg.param_index)
            if self.count is not None and len(seen) >= self.count:
                return True

        if self.count is None:
            raise TimeoutError('一則 PARAM_VALUE 都沒收到')

        for _ in range(retries):
            missing = [i for i in range(self.count) if i not in seen]
            if not missing:
                return True
            print(f'補抓 {len(missing)} 個')
            for i in missing:
                self.m.mav.param_request_read_send(self.ts, self.tc, b'', i)
                deadline = time.monotonic() + idle_timeout
                while time.monotonic() < deadline:
                    msg = self._recv(0.2)
                    if msg in (None, 'other'):
                        continue
                    if self._store(msg) and msg.param_index < self.count:
                        seen.add(msg.param_index)
                    if i in seen:
                        break
        return len(seen) >= self.count

    # ---- 單讀 ----
    def read(self, name, timeout=1.0, retries=3):
        for _ in range(retries):
            self.m.mav.param_request_read_send(
                self.ts, self.tc, name.encode('ascii'), -1)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                msg = self._recv(max(0.05, deadline - time.monotonic()))
                if msg in (None, 'other'):
                    continue
                if self._store(msg) == name:
                    return self.params[name][0]
        raise TimeoutError(f'讀不到 {name}')

    # ---- 寫入 + 確認 ----
    def set(self, name, value, timeout=1.0, retries=3):
        if name not in self.params:
            self.read(name)
        ptype = self.params[name][1]
        want = f32(value) if ptype not in INT_TYPES else int(value)
        for _ in range(retries):
            self.m.mav.param_set_send(
                self.ts, self.tc, name.encode('ascii'),
                self.encode(value, ptype), ptype)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                msg = self._recv(max(0.05, deadline - time.monotonic()))
                if msg in (None, 'other'):
                    continue
                if self._store(msg) != name:
                    continue
                got = self.params[name][0]
                ok = (got == want) if ptype in INT_TYPES \
                    else abs(got - want) <= 1e-6 * max(1.0, abs(want))
                return ok, got
        raise TimeoutError(f'寫 {name} 沒有回應')


if __name__ == '__main__':
    master = mavutil.mavlink_connection('udpin:0.0.0.0:14540',
                                        source_system=255,
                                        source_component=191)
    master.wait_heartbeat()
    pc = ParamClient(master, master.target_system, 1)

    t0 = time.monotonic()
    done = pc.fetch_all()
    print(f'{len(pc.params)}/{pc.count} 個，完整={done}，'
          f'{time.monotonic() - t0:.1f} 秒')

    old = pc.read('MPC_XY_VEL_MAX')
    ok, got = pc.set('MPC_XY_VEL_MAX', 7.5)
    print('寫入', '成功' if ok else '被拒', '，現在是', got)
    pc.set('MPC_XY_VEL_MAX', old)          # 改回去
