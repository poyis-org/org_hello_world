#!/usr/bin/env python3
"""深入篇：照 QGC 的順序把 PX4 的元件中繼資料抓下來。

1. MAV_CMD_REQUEST_MESSAGE 要 COMPONENT_METADATA（397），拿到總表網址和 CRC
2. 用 MAVFTP 讀總表 component_general.json.xz
3. 依總表下載參數（1）、事件（4）、致動器（5）的 JSON；主要網址失敗就換備用網址
4. 每份檔案都用 CRC 驗證，CRC 一樣的下次直接用快取

用法：
  python3 fetch_metadata.py [連線]          # 預設 udpin:0.0.0.0:14540
結果放在 ./metadata/，快取在 ./metadata/cache/
"""
import os
import struct
import sys
import time
import urllib.request

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil      # noqa: E402

from compmeta import (COMP_METADATA_TYPE, GeneralMetadata, MetadataCache,  # noqa: E402
                      mav_crc32, parse_mftp_uri, read_maybe_xz)

M = mavutil.mavlink
OUT = 'metadata'
TARGET = (1, 1)                    # 飛控的系統／元件編號

# ---------- 最小的 MAVFTP 讀檔（不用 burst，夠讀幾十 KB 的中繼資料） ----------

OP_TERMINATE, OP_OPEN_RO, OP_READ = 1, 4, 5
ACK, NAK = 128, 129
ERR_EOF, ERR_NOT_FOUND = 6, 10
HDR = struct.Struct('<HBBBBBBI')   # seq, session, opcode, size, req_opcode, burst_complete, padding, offset


class FtpError(Exception):
    def __init__(self, what, code):
        super().__init__(f'{what}：錯誤碼 {code}')
        self.code = code


class MiniFtp:
    def __init__(self, conn, comp):
        self.conn, self.comp, self.seq = conn, comp, 0

    def request(self, opcode, session=0, size=0, offset=0, data=b'', timeout=0.5, tries=5):
        self.seq = (self.seq + 1) & 0xFFFF
        payload = HDR.pack(self.seq, session, opcode, size, 0, 0, 0, offset) + data
        payload = payload.ljust(251, b'\0')
        for _ in range(tries):     # 逾時就用同一個 seq 重送
            self.conn.mav.file_transfer_protocol_send(0, TARGET[0], self.comp, payload)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                m = self.conn.recv_match(type='FILE_TRANSFER_PROTOCOL', blocking=True, timeout=0.1)
                if m is None:
                    continue
                raw = bytes(m.payload)
                seq, sess, op, sz, req_op, _, _, off = HDR.unpack_from(raw)
                if req_op == opcode and seq == (self.seq + 1) & 0xFFFF:
                    return op, sess, raw[12:12 + sz], off
        raise TimeoutError(f'MAVFTP opcode {opcode} 沒有回應')

    def read_file(self, path):
        op, session, data, _ = self.request(OP_OPEN_RO, size=len(path), data=path.encode())
        if op == NAK:
            raise FtpError(f'開不了 {path}', data[0])
        total = struct.unpack('<I', data[:4])[0]
        buf = bytearray()
        try:
            while len(buf) < total:
                want = min(239, total - len(buf))
                op, _, data, off = self.request(OP_READ, session, want, len(buf))
                if op == NAK:
                    if data[0] == ERR_EOF:
                        break
                    raise FtpError(f'讀 {path}', data[0])
                if off != len(buf):
                    continue           # 不是我們要的那段，再要一次
                buf += data
        finally:
            self.request(OP_TERMINATE, session)
        return bytes(buf)


def download(conn, uri):
    p = parse_mftp_uri(uri)
    if p is None:                      # http/https
        with urllib.request.urlopen(uri, timeout=20) as r:
            return r.read()
    comp, path = p
    ftp = MiniFtp(conn, comp or TARGET[1])
    try:
        return ftp.read_file(path)
    except FtpError as e:
        # 路徑前面要不要加 '/'，我沒有在 v1.17.0 原始碼確認；找不到就換一種再試
        if e.code == ERR_NOT_FOUND and not path.startswith('/'):
            return ftp.read_file('/' + path)
        raise


# ---------- 主流程 ----------

def request_component_metadata(conn, tries=3):
    for _ in range(tries):
        conn.mav.command_long_send(TARGET[0], TARGET[1], M.MAV_CMD_REQUEST_MESSAGE, 0,
                                   M.MAVLINK_MSG_ID_COMPONENT_METADATA, 0, 0, 0, 0, 0, 0)
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            m = conn.recv_match(type=['COMPONENT_METADATA', 'COMMAND_ACK'], blocking=True, timeout=0.2)
            if m is None:
                continue
            if m.get_type() == 'COMMAND_ACK' and m.command == M.MAV_CMD_REQUEST_MESSAGE \
                    and m.result != M.MAV_RESULT_ACCEPTED:
                raise RuntimeError(f'飛控不支援 COMPONENT_METADATA（result={m.result}）')
            if m.get_type() == 'COMPONENT_METADATA':
                return m.uri, m.file_crc
    raise TimeoutError('等不到 COMPONENT_METADATA')


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else 'udpin:0.0.0.0:14540'
    conn = mavutil.mavlink_connection(url, source_system=255, source_component=190)
    conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
    conn.wait_heartbeat(timeout=10)
    os.makedirs(OUT, exist_ok=True)
    cache = MetadataCache(os.path.join(OUT, 'cache'))

    uri, crc = request_component_metadata(conn)
    print(f'總表：{uri}  CRC=0x{crc:08x}')
    raw = cache.get(0, crc)
    if raw is None:
        t0 = time.monotonic()
        packed = download(conn, uri)
        raw = read_maybe_xz(packed)
        print(f'  下載 {len(packed)} B（解壓後 {len(raw)} B），{time.monotonic() - t0:.1f} 秒')
        # 總表的 file_crc 是對 JSON 原文算的（2026-12-19 在 v1.17.0 SITL 實測）；兩種都比，印出哪個對得上
        hit = 'JSON 原文' if mav_crc32(raw) == crc else ('壓縮檔' if mav_crc32(packed) == crc else '都不符')
        print(f'  CRC 比對：{hit}')
        cache.put(0, crc, raw)
    else:
        print('  CRC 沒變，用快取')
    with open(os.path.join(OUT, 'general.json'), 'wb') as f:
        f.write(raw)

    general = GeneralMetadata(raw)
    print('支援的類型：', ', '.join(general.supported()))
    for type_id in (1, 4, 5):
        e = general.entry(type_id)
        if not e:
            continue
        name = COMP_METADATA_TYPE[type_id]
        fcrc = e.get('fileCrc', 0)
        data = cache.get(type_id, fcrc)
        src = '快取'
        if data is None:
            for u in general.uris(type_id):
                try:
                    t0 = time.monotonic()
                    packed = download(conn, u)
                    data = read_maybe_xz(packed)
                    src = f'{u}（{time.monotonic() - t0:.1f} 秒）'
                    break
                except Exception as ex:       # 主要網址失敗就換備用
                    print(f'  {name}：{u} 失敗（{ex}），換下一個')
            if data is None:
                print(f'  {name}：全部網址都失敗')
                continue
            # 各類檔案的 fileCrc 是對 .xz 壓縮檔算的（v1.17.0 的 CMakeLists 傳給 generate_component_general.py 的是 .xz 檔），
            # 總表自己的 file_crc 才是對 JSON 原文算的（2026-12-19 在 v1.17.0 SITL 實測）
            got = mav_crc32(packed)
            ok = '相符' if got == fcrc else f'不符（算出 0x{got:08x}）'
            print(f'  {name}：CRC {ok}')
            if got == fcrc:
                cache.put(type_id, fcrc, data)
        path = os.path.join(OUT, f'{name}.json')
        with open(path, 'wb') as f:
            f.write(data)
        tr = '，有翻譯' if e.get('translationUri') else ''
        print(f'  {name}：{len(data)} B 來自 {src} → {path}{tr}')


if __name__ == '__main__':
    main()
