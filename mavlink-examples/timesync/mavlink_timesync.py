#!/usr/bin/env python3
"""機上電腦這端的 MAVLink 時間同步：回應飛控的 TIMESYNC、自己估 offset、順便記一份可以跟 ULog 對齊的 CSV。

用法（PX4 SITL 給機上電腦的埠是 14540）：
  python3 mavlink_timesync.py                              # 跑 70 秒
  python3 mavlink_timesync.py --seconds 120 --csv onboard.csv
  python3 mavlink_timesync.py --probe-odometry 30          # 另外送 ODOMETRY，看 PX4 怎麼換它的時間戳
  python3 mavlink_timesync.py tcp:127.0.0.1:5760 --request-system-time   # ArduPilot SITL

做的事：
1. 飛控送 TIMESYNC(tc1=0) 來，就用自己的時鐘回 tc1。PX4 要收到 500 個 RTT < 10 ms 的回覆才算收斂，
   之後才會把我們送的 time_usec（視覺、動作捕捉、降落目標）換成它的時間。
2. 自己每 0.1 秒送一次請求，用 tslib.TimesyncFilter 估 offset（= 我們的時間 - 飛控開機時間）。
3. 收到 SYSTEM_TIME 時，另外用「飛控 UTC - 飛控開機時間」估一次，兩個結果應該差不多。
4. --csv 時，每則 ATTITUDE 記一列：我們收到的時間（ns）、它的 time_boot_ms、姿態角。
   ulog_align.py 用這份檔案和飛控的 ULog 驗證對齊。
5. --probe-odometry N：每 0.1 秒送一則 ODOMETRY，time_usec 填「現在 - N 毫秒」，位置姿態全填 NaN
   （EKF 不會用 NaN），只用來觀察 PX4 的 vehicle_visual_odometry.timestamp_sample。只在 SITL 用。

我們的時鐘用 time.time_ns()（UTC），跟 ROS 2 不開 use_sim_time 時的時鐘一樣。
"""
import argparse
import csv
import math
import time

from pymavlink import mavutil

from tslib import TimesyncFilter, offset_from_system_time, percentile, timesync_sample

NAN = float('nan')


def send_timesync(m, tc1, ts1, target_system, target_component):
    """TIMESYNC 的 target_system/target_component 是後來加的擴充欄位，舊的方言定義沒有。"""
    try:
        m.mav.timesync_send(tc1, ts1, target_system, target_component)
    except TypeError:
        m.mav.timesync_send(tc1, ts1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('url', nargs='?', default='udpin:0.0.0.0:14540')
    ap.add_argument('--seconds', type=float, default=70)
    ap.add_argument('--rate', type=float, default=10.0, help='我們送 TIMESYNC 請求的頻率')
    ap.add_argument('--no-reply', action='store_true', help='不回應飛控的 TIMESYNC（看 PX4 沒同步時怎麼做）')
    ap.add_argument('--csv', help='把 ATTITUDE 的收到時間記成 CSV')
    ap.add_argument('--probe-odometry', type=float, metavar='MS', help='送 time_usec = 現在 - MS 毫秒的 ODOMETRY')
    ap.add_argument('--send-system-time', action='store_true', help='每秒送 SYSTEM_TIME 給飛控')
    ap.add_argument('--request-system-time', action='store_true',
                    help='開頭用 SET_MESSAGE_INTERVAL 要飛控每秒送 SYSTEM_TIME（ArduPilot 預設不送）')
    a = ap.parse_args()

    # 系統 1、元件 191（MAV_COMP_ID_ONBOARD_COMPUTER）：和飛控同一架飛機上的機上電腦
    m = mavutil.mavlink_connection(a.url, source_system=1, source_component=191)
    hb = m.wait_heartbeat(timeout=30)
    if hb is None:
        raise SystemExit('30 秒內沒收到心跳')
    fc_sys, fc_comp = m.target_system, m.target_component or 1
    print(f'飛控 {fc_sys}/{fc_comp} autopilot={hb.autopilot}（12=PX4, 3=ArduPilot）')
    if a.request_system_time:
        m.mav.command_long_send(fc_sys, fc_comp, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                mavutil.mavlink.MAVLINK_MSG_ID_SYSTEM_TIME, 1_000_000, 0, 0, 0, 0, 0)

    filt = TimesyncFilter()
    pending = {}                    # 我們送出的 ts1 -> True，用來認自己的回覆
    replies_to_fc = 0
    fc_requests = []                # 飛控的請求：(我們收到的時間 ns, ts1)
    st_offsets = []                 # SYSTEM_TIME 估的 offset（微秒）
    st_minus_ts = []                # 同一時刻 SYSTEM_TIME 估的 offset - TIMESYNC 濾波後的 offset
    samples = []                    # (offset_us, rtt_us, 結果, 收到的時間 ns)
    att_latency_ms = []             # 收到 ATTITUDE 的時間 - (time_boot_ms + offset)：傳輸延遲
    writer = None
    if a.csv:
        f = open(a.csv, 'w', newline='')
        writer = csv.writer(f)
        writer.writerow(['t_ns', 'time_boot_ms', 'roll', 'pitch', 'yaw'])

    period = 1.0 / a.rate
    t_end = time.monotonic() + a.seconds
    next_req = next_hb = next_print = next_odom = next_st = time.monotonic()
    while time.monotonic() < t_end:
        mono = time.monotonic()
        if mono >= next_hb:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                 mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            next_hb += 1.0
        if mono >= next_req:
            ts1 = time.time_ns()
            pending[ts1] = True
            if len(pending) > 64:
                pending.pop(next(iter(pending)))
            send_timesync(m, 0, ts1, fc_sys, fc_comp)
            next_req += period
        if a.probe_odometry is not None and mono >= next_odom:
            t_us = time.time_ns() // 1000 - int(a.probe_odometry * 1000)
            q = [NAN] * 4
            m.mav.odometry_send(t_us, mavutil.mavlink.MAV_FRAME_LOCAL_NED, mavutil.mavlink.MAV_FRAME_BODY_FRD,
                                NAN, NAN, NAN, q, NAN, NAN, NAN, NAN, NAN, NAN, [NAN] * 21, [NAN] * 21,
                                0, mavutil.mavlink.MAV_ESTIMATOR_TYPE_VIO, 100)
            next_odom += 0.1
        if a.send_system_time and mono >= next_st:
            m.mav.system_time_send(time.time_ns() // 1000, 0)
            next_st += 1.0

        msg = m.recv_match(blocking=True, timeout=0.01)
        now = time.time_ns()
        if msg is not None and msg.get_srcSystem() == fc_sys:
            kind = msg.get_type()
            if kind == 'TIMESYNC':
                if msg.tc1 == 0:                                  # 飛控的請求：用我們的時鐘回答
                    fc_requests.append((now, msg.ts1))
                    if not a.no_reply:
                        send_timesync(m, now, msg.ts1, msg.get_srcSystem(), msg.get_srcComponent())
                        replies_to_fc += 1
                elif msg.ts1 in pending:                          # 回答我們的請求
                    pending.pop(msg.ts1)
                    off_ns, rtt_ns = timesync_sample(msg.ts1, msg.tc1, now)
                    samples.append((off_ns / 1000, rtt_ns / 1000, filt.add(off_ns / 1000, rtt_ns / 1000), now))
            elif kind == 'SYSTEM_TIME' and msg.time_unix_usec > 0:
                st_offsets.append(offset_from_system_time(msg.time_unix_usec, msg.time_boot_ms))
                if filt.sequence:
                    st_minus_ts.append(st_offsets[-1] - filt.offset_us)
            elif kind == 'ATTITUDE':
                if filt.sequence:
                    att_latency_ms.append((now / 1000 - (msg.time_boot_ms * 1000 + filt.offset_us)) / 1000)
                if writer:
                    writer.writerow([now, msg.time_boot_ms, f'{msg.roll:.5f}', f'{msg.pitch:.5f}', f'{msg.yaw:.5f}'])

        if mono >= next_print:
            next_print += 2.0
            if samples:
                st = f'，SYSTEM_TIME 估 {st_offsets[-1] / 1e6:.3f} s' if st_offsets else ''
                print(f'offset(我們-飛控) = {filt.offset_us / 1e6:.6f} s，最近 RTT {samples[-1][1] / 1000:.2f} ms，'
                      f'用了 {filt.sequence} 個樣本，{"已收斂" if filt.converged else "還沒收斂"}{st}；'
                      f'飛控請求 {len(fc_requests)} 次，回了 {replies_to_fc} 次', flush=True)
            else:
                print(f'還沒收到我們請求的回覆；飛控請求 {len(fc_requests)} 次', flush=True)

    # ---- 總結 ----
    print('==== 總結')
    used = [s for s in samples if s[2] == 'used']
    print(f'我們的請求：收到回覆 {len(samples)} 個，用了 {len(used)} 個，'
          f'RTT 中位數 {percentile([s[1] for s in samples], 50) / 1000:.2f} ms，'
          f'最大 {max([s[1] for s in samples], default=0) / 1000:.2f} ms')
    if len(used) > 100:
        # 兩邊時鐘走的速度差：前 50 個和後 50 個樣本的 offset 平均值相減，除以經過的時間
        a0, a1 = used[:50], used[-50:]
        d_off = sum(x[0] for x in a1) / 50 - sum(x[0] for x in a0) / 50
        d_t = (sum(x[3] for x in a1) - sum(x[3] for x in a0)) / 50 / 1000
        print(f'offset 濾波後 {filt.offset_us:.0f} us，重置 {filt.resets} 次；'
              f'offset 每秒變 {d_off / d_t * 1e6:.0f} us，也就是兩邊時鐘速度差 {d_off / d_t * 1e6:.0f} ppm')
    if att_latency_ms:
        print(f'ATTITUDE 傳輸延遲（收到時間 - time_boot_ms 換算後）：中位數 {percentile(att_latency_ms, 50):.2f} ms、'
              f'95% {percentile(att_latency_ms, 95):.2f} ms、最大 {max(att_latency_ms):.2f} ms（{len(att_latency_ms)} 則）')
    if st_minus_ts:
        print(f'SYSTEM_TIME 估的 offset 減同一時刻 TIMESYNC 的 offset：中位數 {percentile(st_minus_ts, 50) / 1000:.1f} ms、'
              f'範圍 {min(st_minus_ts) / 1000:.1f} 到 {max(st_minus_ts) / 1000:.1f} ms（共 {len(st_offsets)} 則）')
    else:
        print('沒收到 SYSTEM_TIME（ArduPilot 要設 SR_EXTRA3 或加 --request-system-time；PX4 的 Normal 模式連線不送）')
    if len(fc_requests) > 1:
        span = (fc_requests[-1][0] - fc_requests[0][0]) / 1e9
        ts = [r[1] for r in fc_requests]
        print(f'飛控的請求 {len(fc_requests)} 次，平均每 {span / (len(fc_requests) - 1):.2f} s 一次；'
              f'ts1 的最後幾位數：{[t % 1000 for t in ts[:5]]}')
    if writer:
        f.close()
        print(f'ATTITUDE 收到時間寫在 {a.csv}')


if __name__ == '__main__':
    main()
