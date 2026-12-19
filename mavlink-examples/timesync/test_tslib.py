#!/usr/bin/env python3
"""tslib.py 的測試：python3 -m pytest -v test_tslib.py"""
import random

import pytest

from tslib import (OffsetTrack, TimesyncFilter, companion_to_px4_us, interp, is_unix_us,
                   local_to_px4_us, offset_from_system_time, percentile, pick_timesync_instance,
                   px4_to_companion_us, px4_to_local_us, timesync_sample)

UTC = 1_766_150_000_000_000      # 2025-12 左右的 UNIX 時間（微秒），當機上電腦的時鐘


def exchange(local_send_us, true_offset_us, up_us, down_us):
    """模擬一次來回：本地送出、對方收到時蓋章、本地收到。回傳 (ts1, tc1, now)，單位 ns。"""
    remote_rx = local_send_us + up_us - true_offset_us
    now = local_send_us + up_us + down_us
    return local_send_us * 1000, remote_rx * 1000, now * 1000


def test_symmetric_delay_gives_exact_offset():
    ts1, tc1, now = exchange(UTC, true_offset_us=UTC - 50_000_000, up_us=800, down_us=800)
    off, rtt = timesync_sample(ts1, tc1, now)
    assert off // 1000 == UTC - 50_000_000
    assert rtt == 1_600_000


def test_asymmetric_delay_error_is_half_the_difference():
    true = 123_456_789
    ts1, tc1, now = exchange(UTC, true, up_us=3000, down_us=1000)
    off, _ = timesync_sample(ts1, tc1, now)
    assert off // 1000 - true == (1000 - 3000) // 2    # 誤差 = (回程 - 去程) / 2


def test_px4_formula_sign():
    # PX4 送請求 (ts1 = PX4 開機 50 s)，機上電腦回 tc1 = UTC。PX4 算出的 offset = PX4 - 機上電腦，是很大的負數
    ts1 = 50_000_000 * 1000
    tc1 = (UTC + 500) * 1000
    now = (50_000_000 + 1000) * 1000
    off, _ = timesync_sample(ts1, tc1, now)
    assert off // 1000 == 50_000_500 - UTC - 500


def test_filter_needs_500_samples_to_converge():
    f = TimesyncFilter()
    for i in range(499):
        assert f.add(1000.0, 2000) == 'used'
    assert not f.converged and f.sync_stamp(10) is None
    f.add(1000.0, 2000)
    assert f.converged
    assert f.sync_stamp(10) == 1010


def test_high_rtt_samples_are_ignored():
    f = TimesyncFilter()
    assert f.add(5.0, 10_000) == 'rtt'          # 剛好 10 ms 也不收（PX4 是 rtt < 10 ms）
    assert f.sequence == 0
    assert f.add(5.0, 9_999) == 'used'


def test_filter_tracks_noisy_offset():
    random.seed(1)
    f = TimesyncFilter()
    true = -1_766_150_000_000_000 + 42_000_000
    for _ in range(800):
        up, down = random.uniform(100, 3000), random.uniform(100, 3000)
        off = true + (down - up) / 2
        f.add(off, up + down)
    assert f.converged
    assert abs(f.offset_us - true) < 300        # 1.5 ms 的不對稱雜訊平均後剩幾百微秒


def test_filter_follows_slow_drift():
    f = TimesyncFilter()
    true = 0.0
    for i in range(3000):                      # 10 Hz、300 秒，時鐘漂 20 ppm
        true = 20e-6 * i * 100_000
        f.add(true, 1000)
    assert abs(f.offset_us - true) < 50        # 有估斜率，所以幾乎沒有落後


def test_time_jump_resets_after_eleven_bad_samples():
    f = TimesyncFilter()
    for _ in range(500):
        f.add(0.0, 1000)
    for i in range(10):
        assert f.add(1_000_000.0, 1000) == 'deviation'
    assert f.add(1_000_000.0, 1000) == 'reset'
    assert f.sequence == 0 and f.resets == 1
    f.add(1_000_000.0, 1000)
    assert f.offset_us == 1_000_000.0


def test_mavros_deviation_limit_is_10ms():
    f = TimesyncFilter(max_deviation_us=10_000)
    for _ in range(500):
        f.add(0.0, 1000)
    assert f.add(20_000.0, 1000) == 'deviation'


def test_conversions_round_trip():
    off = UTC - 60_000_000                      # 機上電腦 - PX4
    assert px4_to_local_us(60_000_000, off) == UTC
    assert local_to_px4_us(UTC, off) == 60_000_000
    est = -off                                  # PX4 timesync_status.estimated_offset 的正負相反
    assert companion_to_px4_us(UTC, est) == 60_000_000
    assert px4_to_companion_us(60_000_000, est) == UTC


def test_system_time_offset():
    assert offset_from_system_time(UTC, 60_000) == UTC - 60_000_000


def test_unix_or_boot():
    assert not is_unix_us(3_600_000_000)        # 開機一小時
    assert is_unix_us(UTC)


def test_offset_track_interpolates_and_converts():
    tr = OffsetTrack([10_000_000, 20_000_000], [-UTC, -UTC + 100])
    assert tr.at_px4(15_000_000) == -UTC + 50
    assert tr.at_px4(0) == -UTC
    px4 = tr.companion_to_px4(UTC + 15_000_000 - 50)
    assert abs(px4 - 15_000_000) <= 1


def test_offset_track_needs_data():
    with pytest.raises(ValueError):
        OffsetTrack([], [])


def test_pick_instance():
    assert pick_timesync_instance([(0, 0, 70), (1, 2, 70)]) == 1
    assert pick_timesync_instance([(0, 0, 90), (1, 2, 70)]) == 0
    assert pick_timesync_instance([]) is None


def test_interp_and_percentile():
    assert interp([0, 10], [0, 100], 5) == 50
    assert interp([0, 10], [0, 100], 20) == 100
    assert percentile([3, 1, 2], 50) == 2
