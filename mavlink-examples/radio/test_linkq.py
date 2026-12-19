"""linkq.py 的單元測試：python3 -m pytest test_linkq.py"""
import pytest

from linkq import (FAIR, GOOD, POOR, LinkQueue, QualityGovernor, SeqLossTracker,
                   classify, delta16, fade_margin_db, fspl_db, loss_probability,
                   range_factor, sik_rssi_to_dbm, triangle_margin)


def test_rssi_and_margin():
    assert sik_rssi_to_dbm(0) == pytest.approx(-127.0)
    assert sik_rssi_to_dbm(190) == pytest.approx(-27.0)
    assert fade_margin_db(100, 62) == pytest.approx(20.0)
    assert range_factor(6.0206) == pytest.approx(2.0, rel=1e-3)
    assert range_factor(18) == pytest.approx(7.94, rel=1e-2)


def test_fspl():
    # 915 MHz、1 km 約 91.7 dB
    assert fspl_db(1000, 915) == pytest.approx(91.67, abs=0.05)
    assert fspl_db(2000, 915) - fspl_db(1000, 915) == pytest.approx(6.02, abs=0.01)


def test_delta16_wraps():
    assert delta16(5, 3) == 2
    assert delta16(2, 65534) == 4


def test_seq_tracker_gap_and_wrap():
    t = SeqLossTracker()
    src = (1, 1)
    for s in (250, 251, 252, 255, 0, 1):   # 漏 253、254
        t.update(src, s)
    assert t.window() == (6, 2, pytest.approx(2 / 8))
    assert t.window() == (0, 0, 0.0)


def test_seq_tracker_duplicate_and_sources():
    t = SeqLossTracker()
    t.update((1, 1), 10)
    t.update((1, 1), 11)
    t.update((1, 1), 11)                    # 重複
    t.update((1, 1), 9)                     # 亂序
    t.update((1, 1), 12)
    t.update((51, 68), 200)                 # 另一個來源有自己的序號
    t.update((51, 68), 202)
    r, lost, _ = t.window()
    assert (r, lost) == (7, 1)


def test_classify():
    assert classify(20, 0.0, 90) == GOOD
    assert classify(10, 0.0, 90) == FAIR
    assert classify(20, 0.08, 90) == FAIR
    assert classify(20, 0.0, 40) == FAIR
    assert classify(5, 0.0, 90) == POOR
    assert classify(None, 0.2, None) == POOR
    assert classify(None, 0.0, None) == GOOD


def test_governor_hysteresis():
    g = QualityGovernor(down_after=2, up_after=3)
    assert not g.update(POOR)
    assert g.update(POOR) and g.level == POOR          # 連兩次才降，一次降到底
    assert not g.update(GOOD) and not g.update(GOOD)
    assert g.update(GOOD) and g.level == FAIR           # 升級一次只升一級
    assert not g.update(GOOD)
    assert not g.update(FAIR)                           # 中斷計數
    assert not g.update(GOOD) and not g.update(GOOD)
    assert g.update(GOOD) and g.level == GOOD


def test_link_queue():
    q = LinkQueue(rate_bps=1000, capacity=2048)
    assert q.offer(1500)
    assert not q.offer(600) and q.dropped == 1
    assert q.free_percent() == 27
    assert q.delay() == pytest.approx(1.5)
    q.drain(1.0)
    assert q.fill == pytest.approx(500)
    q.drain(10)
    assert q.fill == 0 and q.free_percent() == 100


def test_profiles():
    assert triangle_margin(0, 30, 0, 100) == 30
    assert triangle_margin(50, 30, 0, 100) == 0
    assert triangle_margin(75, 30, 0, 100) == pytest.approx(15)
    assert loss_probability(15) == 0
    assert loss_probability(5) == pytest.approx(0.25)
    assert loss_probability(-3) == 1
