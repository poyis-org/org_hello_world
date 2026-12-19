#!/usr/bin/env python3
"""深入篇：完整的事件接收端。補要掉的事件、用中繼資料把 ID 翻成文字。

用法：
  python3 events_listen.py [連線] [--meta 檔案 ...] [--drop 0.3] [--profile dev]

  --meta    all_events.json(.xz)，可給多個（例如再加 libevents 的 common.json）；
            fetch_metadata.py 下載的檔案在 ./metadata/ 底下
  --drop    故意丟掉這個比例的 EVENT，用來看補要的流程（只丟第一次收到的，補回來的不丟）
  --profile 描述裡 <profile> 標籤用哪個設定，預設 normal
"""
import argparse
import os
import random
import time

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil      # noqa: E402

from evlib import EventMetadata, level_name, load_json, split_id, split_log_levels  # noqa: E402
from evseq import EventReceiver    # noqa: E402

M = mavutil.mavlink


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('url', nargs='?', default='udpin:0.0.0.0:14540')
    ap.add_argument('--meta', nargs='*', default=[])
    ap.add_argument('--drop', type=float, default=0.0)
    ap.add_argument('--profile', default='normal')
    a = ap.parse_args()

    meta = EventMetadata(*[load_json(p) for p in a.meta]) if a.meta else None
    conn = mavutil.mavlink_connection(a.url, source_system=255, source_component=190)

    def send_request(src, first, last):
        print(f'           → REQUEST_EVENT {first}..{last} 給 {src}')
        conn.mav.request_event_send(src[0], src[1], first, last)

    rx = EventReceiver(send_request)
    seen_once = set()          # --drop 用：同一則只丟第一次
    next_hb = 0.0
    start = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if now >= next_hb:
                next_hb = now + 1
                conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0,
                                        M.MAV_STATE_ACTIVE)
            rx.tick(now)
            msg = conn.recv_match(type=['EVENT', 'CURRENT_EVENT_SEQUENCE', 'RESPONSE_EVENT_ERROR'],
                                  blocking=True, timeout=0.02)
            if msg is None:
                continue
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            kind = msg.get_type()

            if kind == 'CURRENT_EVENT_SEQUENCE':
                rx.on_current_sequence(src, msg.sequence, msg.flags, now)
                continue
            if kind == 'RESPONSE_EVENT_ERROR':
                if msg.target_system in (0, 255) and msg.target_component in (0, 190):
                    print(f'           ← 對方已沒有 #{msg.sequence}，最舊還有 #{msg.sequence_oldest_available}')
                    rx.on_error(src, msg.sequence, msg.sequence_oldest_available, now)
                continue

            # EVENT：只處理廣播或指名給我們的
            if msg.destination_system not in (0, 255) or msg.destination_component not in (0, 190):
                continue
            key = (src, msg.sequence)
            if a.drop and key not in seen_once and random.random() < a.drop:
                seen_once.add(key)
                print(f'           ✗ 故意丟掉 #{msg.sequence}')
                continue
            seen_once.add(key)

            status = rx.on_event(src, msg.sequence, now, msg.event_time_boot_ms)
            if status == 'dup':
                continue
            ext, internal = split_log_levels(msg.log_levels)
            if level_name(ext) in ('Protocol', 'Disabled'):
                continue                     # 不是給人看的
            ns, sub = split_id(msg.id)
            text = desc = group = None
            if meta:
                try:
                    text, desc, group = meta.render(msg.id, msg.arguments, a.profile)
                except (KeyError, ValueError) as e:
                    text = f'（中繼資料解不開：{e}）'
            if text is None:
                text = f'未知事件 0x{msg.id:08x}（元件 {ns}、子編號 {sub}）'
            late = ' 補收' if status == 'late' else ''
            grp = f' [{group}]' if group and group != 'default' else ''
            print(f'{now - start:8.2f}s #{msg.sequence:<5} {level_name(ext):<8}{grp} {text}{late}')
            if desc:
                for line in desc.strip().splitlines():
                    print(f'{"":20}{line}')
    except KeyboardInterrupt:
        pending = sum(len(s.missing) for s in rx.sources.values())
        print(f'\n補要 {rx.requests} 次，確定遺失 {rx.lost} 則，還在等 {pending} 則')


if __name__ == '__main__':
    main()
