import struct
import sys
import time
import zlib
from pymavlink import mavutil

# payload 前 12 個位元組：seq, session, opcode, size, req_opcode, burst_complete, padding, offset
HDR = struct.Struct('<HBBBBBBI')
MAX_DATA = 239                       # 251 - 12

OP = dict(TERMINATE=1, RESET=2, LIST=3, OPEN_RO=4, READ=5, CRC32=14, BURST=15,
          ACK=128, NAK=129)
ERR = {0: 'None', 1: 'Fail', 2: 'FailErrno', 3: 'InvalidDataSize', 4: 'InvalidSession',
       5: 'NoSessionsAvailable', 6: 'EOF', 7: 'UnknownCommand', 8: 'FileExists',
       9: 'FileProtected', 10: 'FileNotFound'}


class Reply:
    def __init__(self, raw):
        (self.seq, self.session, self.opcode, self.size, self.req_opcode,
         self.burst_complete, _, self.offset) = HDR.unpack_from(raw)
        self.data = raw[12:12 + self.size]

    @property
    def error(self):                 # NAK 的錯誤碼在 data[0]，FailErrno 時 data[1] 是 errno
        return self.data[0] if self.opcode == OP['NAK'] and self.size else None


class FtpError(Exception):
    def __init__(self, what, reply):
        code = reply.error
        extra = f' errno={reply.data[1]}' if code == 2 and reply.size > 1 else ''
        super().__init__(f'{what}: NAK {ERR.get(code, code)}{extra}')
        self.code = code


class MavFtp:
    def __init__(self, master, timeout=0.1, retries=6):
        self.m = master
        self.timeout = timeout       # 規範建議 50 ms；Python 加 UDP 抓寬一點
        self.retries = retries       # 規範建議重送 6 次
        self.seq = 0

    # ---- 收發 ----
    def _send(self, seq, opcode, session=0, size=0, offset=0, data=b''):
        raw = HDR.pack(seq, session, opcode, size, 0, 0, 0, offset) + data
        self.m.mav.file_transfer_protocol_send(
            0, self.m.target_system, self.m.target_component,
            list(raw.ljust(251, b'\0')))

    def _recv(self, timeout):
        msg = self.m.recv_match(type='FILE_TRANSFER_PROTOCOL', blocking=True, timeout=timeout)
        if msg is None or msg.get_srcSystem() != self.m.target_system:
            return None
        return Reply(bytes(msg.payload))

    def request(self, opcode, **kw):
        '''送一個請求，等它的 ACK 或 NAK；逾時用同一個 seq 重送。'''
        self.seq = (self.seq + 1) & 0xFFFF
        for _ in range(self.retries + 1):
            self._send(self.seq, opcode, **kw)
            deadline = time.time() + self.timeout
            while time.time() < deadline:
                r = self._recv(deadline - time.time())
                # 回覆的 seq 是請求的 seq 或 +1，依實作不同；兩種都收
                if r and r.req_opcode == opcode and r.seq in (self.seq, (self.seq + 1) & 0xFFFF):
                    return r
        raise TimeoutError(f'opcode {opcode} 沒有回應')

    # ---- 指令 ----
    def reset(self):
        '''PX4 只有一個 session；開檔前先清掉上次沒關的。'''
        self.seq = (self.seq + 1) & 0xFFFF
        self._send(self.seq, OP['RESET'])        # 不等回覆，稍等一下就好
        time.sleep(self.timeout)

    def list_dir(self, path):
        '''回傳 [(類型, 名稱, 大小)]，類型 F 是檔案、D 是資料夾。'''
        entries, index = [], 0
        p = path.encode()
        while True:
            r = self.request(OP['LIST'], size=len(p), offset=index, data=p)
            if r.opcode == OP['NAK']:
                if r.error == 6:                 # EOF：列完了
                    return entries
                raise FtpError(f'列出 {path}', r)
            for item in r.data.split(b'\0'):
                if not item:
                    continue
                index += 1                       # S（跳過）也要算進編號
                kind, rest = chr(item[0]), item[1:].decode(errors='replace')
                if kind == 'S':
                    continue
                name, _, size = rest.partition('\t')
                entries.append((kind, name, int(size) if size else 0))

    def crc32(self, path, timeout=5.0):
        '''飛控要讀完整個檔案才算得出來，逾時給長一點。'''
        p = path.encode()
        saved, self.timeout = self.timeout, timeout
        try:
            r = self.request(OP['CRC32'], size=len(p), data=p)
        finally:
            self.timeout = saved
        if r.opcode == OP['NAK']:
            raise FtpError(f'算 {path} 的 CRC', r)
        return struct.unpack_from('<I', r.data)[0]

    def download(self, path, local, quiet=0.5):
        self.reset()
        p = path.encode()
        r = self.request(OP['OPEN_RO'], size=len(p), data=p)
        if r.opcode == OP['NAK']:
            raise FtpError(f'開啟 {path}', r)
        session = r.session
        file_size = struct.unpack_from('<I', r.data)[0]
        buf = bytearray(file_size)
        got = []                                 # 收到的 (起點, 終點)
        t0 = time.time()

        # 1. burst：要一次，飛控連續送，不用每塊都等
        next_ofs = 0
        while next_ofs < file_size:
            self.seq = (self.seq + 1) & 0xFFFF
            self._send(self.seq, OP['BURST'], session=session, size=MAX_DATA, offset=next_ofs)
            start = next_ofs
            while True:
                r = self._recv(quiet)
                if r is None:
                    break                        # 安靜了：這一波結束
                if r.req_opcode != OP['BURST']:
                    continue
                if r.opcode == OP['NAK']:
                    if r.error == 6:             # EOF
                        next_ofs = file_size
                        break
                    raise FtpError('burst 讀取', r)
                end = min(r.offset + r.size, file_size)
                buf[r.offset:end] = r.data[:end - r.offset]
                got.append((r.offset, end))
                next_ofs = max(next_ofs, end)
                if r.burst_complete:
                    break
            if next_ofs == start:                # 一整波都沒進度，就交給下面補洞
                break

        # 2. 補洞：缺的地方用 ReadFile 一塊一塊要
        for hole_start, hole_end in holes(got, file_size):
            ofs = hole_start
            while ofs < hole_end:
                n = min(MAX_DATA, hole_end - ofs)
                r = self.request(OP['READ'], session=session, size=n, offset=ofs)
                if r.opcode == OP['NAK']:
                    raise FtpError(f'讀取偏移 {ofs}', r)
                buf[ofs:ofs + r.size] = r.data
                got.append((ofs, ofs + r.size))
                ofs += r.size

        # 3. 收尾：結束 session，再補一個 reset
        self.seq = (self.seq + 1) & 0xFFFF
        self._send(self.seq, OP['TERMINATE'], session=session)
        self.reset()

        with open(local, 'wb') as f:
            f.write(buf)
        dt = max(time.time() - t0, 1e-3)
        print(f'  {file_size} B，{dt:.1f} 秒，{file_size / dt / 1024:.1f} KiB/s')
        return (~zlib.crc32(buf, 0xFFFFFFFF)) & 0xFFFFFFFF   # 和飛控同一種 CRC32：初值 0、結尾不反相


def holes(got, size):
    '''從收到的區段算出還缺哪些 (起點, 終點)。'''
    out, pos = [], 0
    for a, b in sorted(got):
        if a > pos:
            out.append((pos, a))
        pos = max(pos, b)
    if pos < size:
        out.append((pos, size))
    return out


if __name__ == '__main__':
    master = mavutil.mavlink_connection(
        'udpin:0.0.0.0:14540', source_system=255, source_component=191)
    master.wait_heartbeat()
    ftp = MavFtp(master)

    root = sys.argv[1] if len(sys.argv) > 1 else '/fs/microsd/log'
    days = sorted(name for kind, name, _ in ftp.list_dir(root) if kind == 'D')
    print('日期資料夾：', days)
    folder = f'{root}/{days[-1]}'
    files = sorted((name, size) for kind, name, size in ftp.list_dir(folder)
                   if kind == 'F' and name.endswith('.ulg'))
    name, size = files[-1]
    print(f'最新的日誌：{folder}/{name}，{size} B')

    local_crc = ftp.download(f'{folder}/{name}', name)
    remote_crc = ftp.crc32(f'{folder}/{name}')
    print('CRC 一致' if local_crc == remote_crc else
          f'CRC 不同：本機 {local_crc:08x}，飛控 {remote_crc:08x}')
