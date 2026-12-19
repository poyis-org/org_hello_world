#!/usr/bin/env python3
"""把機上電腦的紀錄（用機上電腦時鐘）對到 PX4 的 ULog（用 PX4 開機時間）。

用法：
  python3 ulog_align.py 飛控.ulg 機上電腦.csv [--column t_ns] [--out aligned.csv] [--windows]
    機上電腦.csv 至少要有一欄機上電腦的時間（預設欄名 t_ns，單位 ns；欄名結尾是 _us 就當微秒）。
    mavlink_timesync.py --csv 產生的檔案多了 time_boot_ms，會順便算傳輸延遲來檢查對齊。
  python3 ulog_align.py 飛控.ulg                      # 只印 ULog 裡跟時間有關的資訊

兩種對法：
A. timesync_status：PX4 每秒記一次 estimated_offset（= PX4 - 機上電腦）和這一筆的原始值 observed_offset，
   要機上電腦有回 PX4 的 TIMESYNC（MAVROS 預設會）或走 uXRCE-DDS（SYNCT=1）。兩種都換算一次給你比較。
B. boot_time_utc_us：ULog 開頭記的「開機那一刻的 UTC」，機上電腦用 UTC 時鐘時可以用。
   PX4 的 UTC 來自 GPS（差 5 秒以上才校）或 SITL 主機時鐘，誤差可能到秒級，只適合粗對。
需要 pyulog（pip install pyulog）。
"""
import argparse
import csv
import math
import sys

from pyulog import ULog

from tslib import OffsetTrack, interp, percentile, pick_timesync_instance


def timesync_track(ulog, column='estimated_offset'):
    """回傳 (OffsetTrack, 說明文字)，沒有可用的 timesync_status 就回 (None, 原因)。
    column 用 estimated_offset（PX4 濾波後、它自己在用的值）或 observed_offset（每一筆的原始值）。"""
    inst = []
    for d in ulog.data_list:
        if d.name == 'timesync_status':
            src = d.data['source_protocol']
            inst.append((d.multi_id, int(src[-1]) if len(src) else -1, len(src)))
    chosen = pick_timesync_instance(inst)
    if chosen is None:
        return None, 'ULog 裡沒有 timesync_status（PX4 沒有發起過同步，或機上電腦沒回應）'
    d = ulog.get_dataset('timesync_status', chosen)
    t, off, rtt = d.data['timestamp'], d.data[column], d.data['round_trip_time']
    names = {0: '不明（MAVLink 的同步在 v1.17.0 標成 0）', 1: 'MAVLink', 2: 'DDS'}
    src = int(d.data['source_protocol'][-1])
    info = (f'timesync_status 實例 {chosen}（全部 {inst}），來源 {names.get(src, src)}，{len(t)} 筆，'
            f'{column} 從 {off[0]} 到 {off[-1]} us（差 {int(off[-1]) - int(off[0])} us），'
            f'RTT 中位數 {percentile(list(rtt), 50):.0f} us')
    return OffsetTrack([int(x) for x in t], [int(x) for x in off]), info


def boot_time_utc(ulog):
    v = ulog.msg_info_dict.get('boot_time_utc_us')
    ref = ulog.msg_info_dict.get('time_ref_utc', 0)     # SDLOG_UTC_OFFSET * 60（秒），預設 0
    return (int(v) - int(ref) * 1_000_000) if v is not None else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('ulog')
    ap.add_argument('csv', nargs='?')
    ap.add_argument('--column', default='t_ns')
    ap.add_argument('--out')
    ap.add_argument('--windows', action='store_true', help='延遲檢查分成每 10 秒一段印出來')
    a = ap.parse_args()

    ulog = ULog(a.ulog)
    track, info = timesync_track(ulog)
    print(info)
    raw, _ = timesync_track(ulog, 'observed_offset')
    boot_utc = boot_time_utc(ulog)
    print(f'boot_time_utc_us = {boot_utc}' if boot_utc else 'ULog 沒有 boot_time_utc_us（PX4 開機時不知道 UTC）')
    if track and boot_utc:
        # 機上電腦用 UTC 時，兩種方法的 offset 應該差不多：-estimated_offset ≈ boot_time_utc_us
        diff = -track.o[-1] - boot_utc
        print(f'兩種方法的差距：{diff / 1000:.1f} ms（機上電腦時鐘不是 UTC 時，這個數字沒有意義）')
    if not a.csv:
        return 0

    rows = list(csv.DictReader(open(a.csv, newline='')))
    if not rows:
        print('CSV 是空的')
        return 1
    scale = 1000 if a.column.endswith('_ns') else 1        # 換成微秒
    comp_us = [int(r[a.column]) // scale for r in rows]

    methods = {}
    if track:
        methods['estimated_offset'] = [track.companion_to_px4(t) for t in comp_us]
        methods['observed_offset'] = [raw.companion_to_px4(t) for t in comp_us]
    if boot_utc:
        methods['boot_time_utc_us'] = [t - boot_utc for t in comp_us]
    if not methods:
        print('兩種方法都不能用')
        return 1

    # 檢查：CSV 有 time_boot_ms 時，換算後的「收到時間」- 飛控蓋的時間 = 傳輸延遲，應該是小的正數
    if 'time_boot_ms' in rows[0]:
        boot_us = [int(r['time_boot_ms']) * 1000 for r in rows]
        if track:
            # ULog 只記到它關檔為止（SITL 預設 SDLOG_MODE=1：上鎖就停），範圍外的換算只是外插，不算進來
            keep = [track.t[0] <= b <= track.t[-1] for b in boot_us]
            print(f'CSV {len(rows)} 筆，落在 ULog timesync_status 的時間範圍內 {sum(keep)} 筆')
        else:
            keep = [True] * len(rows)
        for name, px4 in methods.items():
            lat = [(p - b) / 1000 for p, b, k in zip(px4, boot_us, keep) if k]
            print(f'[{name}] 換算後收到時間 - time_boot_ms：最小 {min(lat):.2f} ms、中位數 {percentile(lat, 50):.2f} ms、'
                  f'95% {percentile(lat, 95):.2f} ms、最大 {max(lat):.2f} ms（{len(lat)} 筆）')
            if a.windows:
                # 每 10 秒（PX4 時間）一段，看延遲大的是不是集中在某個時段
                seg = {}
                for b, l in zip([b for b, k in zip(boot_us, keep) if k], lat):
                    seg.setdefault(b // 10_000_000, []).append(l)
                print('    ' + '；'.join(f'{k * 10}-{k * 10 + 10} s 中位數 {percentile(v, 50):.1f} 最大 {max(v):.1f}'
                                        for k, v in sorted(seg.items())))

    if a.out:
        # 範例：把 ULog 的 vehicle_attitude 時間軸接上，每一列附上換算後的 PX4 時間
        best = methods.get('estimated_offset') or methods['boot_time_utc_us']
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(list(rows[0].keys()) + ['px4_us'])
            for r, p in zip(rows, best):
                w.writerow(list(r.values()) + [int(p)])
        print(f'寫好 {a.out}（多一欄 px4_us，可以直接跟 ULog 的 timestamp 比）')

    # 示範用 PX4 時間去內插 ULog 的資料：比對 CSV 的偏航和 ULog 的 vehicle_attitude
    if 'yaw' in rows[0] and 'estimated_offset' in methods:
        try:
            att = ulog.get_dataset('vehicle_attitude')
        except (KeyError, IndexError, ValueError):
            att = None
        if att is not None:
            t = [int(x) for x in att.data['timestamp']]
            qw, qz = att.data['q[0]'], att.data['q[3]']
            qx, qy = att.data['q[1]'], att.data['q[2]']
            yaw = [math.atan2(2 * (w_ * z_ + x_ * y_), 1 - 2 * (y_ * y_ + z_ * z_))
                   for w_, x_, y_, z_ in zip(qw, qx, qy, qz)]
            errs = []
            for r, p in zip(rows, methods['estimated_offset']):
                if t[0] <= p <= t[-1]:
                    e = float(r['yaw']) - interp(t, yaw, p)
                    errs.append(abs(math.atan2(math.sin(e), math.cos(e))))
            if errs:
                print(f'用換算後的時間內插 ULog vehicle_attitude 的偏航，和 CSV 的偏航差：'
                      f'中位數 {math.degrees(percentile(errs, 50)):.3f} 度、最大 {math.degrees(max(errs)):.3f} 度')
    return 0


if __name__ == '__main__':
    sys.exit(main())
