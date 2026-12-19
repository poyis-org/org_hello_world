import time
from pymavlink import mavutil

CHUNK = 90          # 一則 LOG_DATA 最多帶 90 個位元組

master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=191)
master.wait_heartbeat()
print(f'連上飛控：system {master.target_system}')


def list_logs(timeout=3.0):
    '''送 LOG_REQUEST_LIST，收齊每一則 LOG_ENTRY。'''
    master.mav.log_request_list_send(
        master.target_system, master.target_component, 0, 0xFFFF)  # 0 到 0xFFFF = 全部
    entries = {}
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type='LOG_ENTRY', blocking=True, timeout=0.5)
        if msg is None:
            continue
        if msg.num_logs == 0:              # 飛控上一個日誌都沒有
            return []
        entries[msg.id] = msg
        deadline = time.time() + 1.0       # 每收到一則就再多等 1 秒
        if len(entries) >= msg.num_logs:
            break
    return sorted(entries.values(), key=lambda e: e.id)


def to_ranges(chunks):
    '''把缺的區塊編號 [3, 4, 5, 9] 合併成 [(3*90, 3*90), (9*90, 90)] 這種 (起點, 長度)。'''
    ranges = []
    for i in chunks:
        if ranges and ranges[-1][0] + ranges[-1][1] == i * CHUNK:
            ranges[-1] = (ranges[-1][0], ranges[-1][1] + CHUNK)
        else:
            ranges.append((i * CHUNK, CHUNK))
    return ranges


def download(entry, path, quiet=0.5, max_rounds=20):
    '''先要整個檔案，安靜 quiet 秒就算這一輪結束；缺的區塊下一輪再要。'''
    size = entry.size
    buf = bytearray(size)
    n_chunks = (size + CHUNK - 1) // CHUNK
    got = set()
    todo = [(0, size)]
    t0 = time.time()
    for rnd in range(max_rounds):
        for ofs, count in todo:            # 一次只發一個請求，收完再發下一個
            master.mav.log_request_data_send(
                master.target_system, master.target_component, entry.id, ofs, count)
            while True:
                msg = master.recv_match(type='LOG_DATA', blocking=True, timeout=quiet)
                if msg is None:            # 安靜了：這個請求結束
                    break
                if msg.id != entry.id or msg.count == 0:
                    continue
                end = min(msg.ofs + msg.count, size)
                buf[msg.ofs:end] = bytes(msg.data[:end - msg.ofs])
                got.add(msg.ofs // CHUNK)
        missing = [i for i in range(n_chunks) if i not in got]
        print(f'  第 {rnd + 1} 輪：{len(got)}/{n_chunks} 塊，'
              f'{len(got) * CHUNK / max(time.time() - t0, 1e-3) / 1024:.1f} KiB/s')
        if not missing:
            break
        todo = to_ranges(missing)
    master.mav.log_request_end_send(master.target_system, master.target_component)
    with open(path, 'wb') as f:
        f.write(buf)
    return not missing


logs = list_logs()
if not logs:
    raise SystemExit('飛控上沒有日誌，先解鎖再上鎖一次，讓它記一份')

for e in logs:
    when = time.strftime('%Y-%m-%d %H:%M', time.gmtime(e.time_utc)) if e.time_utc else '時間未知'
    print(f'  #{e.id:<3d} {e.size / 1e6:7.2f} MB  {when} UTC')

latest = logs[-1]
path = f'log_{latest.id}.ulg'
ok = download(latest, path)
print('完整' if ok else '還有缺塊', '→', path)

with open(path, 'rb') as f:
    print('是 ULog 檔：', f.read(7) == b'ULog\x01\x12\x35')
