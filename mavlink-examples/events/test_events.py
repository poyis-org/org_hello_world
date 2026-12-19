"""純計算部分的單元測試：python3 -m pytest -q test_events.py"""
import lzma
import os
import struct
import zlib

import pytest

from compmeta import (GeneralMetadata, MetadataCache, mav_crc32, mav_crc32_fast,
                      parse_mftp_uri, read_maybe_xz)
from evlib import (EventMetadata, decode_args, encode_args, event_id, fnv1a32,
                   load_json, render_text, split_id, split_log_levels)
from evseq import RESET_FLAG, EventReceiver, newer

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------- ID 與等級 ----------

def test_fnv1a_vectors():
    # FNV-1a 32 位元的公開測試值
    assert fnv1a32('') == 0x811C9DC5
    assert fnv1a32('a') == 0xE40C292C
    assert fnv1a32('foobar') == 0xBF9CF968


def test_event_id_layout():
    eid = event_id('mymodule_test')
    comp, sub = split_id(eid)
    assert comp == 1
    assert sub == fnv1a32('mymodule_test') & 0xFFFFFF
    assert split_id(event_id('x', component_id=0))[0] == 0


def test_log_levels():
    # {external=Error(3), internal=Info(6)} -> 0x63
    assert split_log_levels(0x63) == (3, 6)


# ---------- 引數 ----------

def test_args_roundtrip_no_padding():
    types = ['uint8_t', 'float', 'int16_t', 'uint32_t']
    raw = encode_args(types, [7, 1.5, -2, 70000])
    assert len(raw) == 40
    # 1 + 4 + 2 + 4 = 11 B，中間沒有對齊填充
    assert raw[1:5] == struct.pack('<f', 1.5)
    assert decode_args(types, raw) == [7, 1.5, -2, 70000]


def test_args_too_short():
    with pytest.raises(ValueError):
        decode_args(['uint32_t'], b'\x01\x02')


# ---------- 文字 ----------

def test_render_placeholders_units_and_tags():
    t = 'Alt {1:.1m_v}, set by <param>MIS_TAKEOFF_ALT</param> \\{literal\\}'
    assert render_text(t, [12.345]) == 'Alt 12.3 m, set by MIS_TAKEOFF_ALT {literal\\}'


def test_render_profile():
    t = 'A<profile name="dev"> dev</profile><profile name="!dev"> user</profile>'
    assert render_text(t, [], 'dev') == 'A dev'
    assert render_text(t, [], 'normal') == 'A user'


def test_render_links():
    assert render_text('See <a>https://docs.px4.io</a>', []) == 'See https://docs.px4.io'
    assert render_text('<a href="https://x.io">doc</a>', []) == 'doc (https://x.io)'


# ---------- 中繼資料 ----------

@pytest.fixture
def meta():
    return EventMetadata(load_json(os.path.join(HERE, 'sample_events.json')))


def test_metadata_common_enum(meta):
    eid = (0 << 24) | 1103
    msg, _, group = meta.render(eid, encode_args(['uint8_t'], [2]))
    assert msg == 'Calibration Complete: Aborted'
    assert group == 'calibration'


def test_metadata_px4_float_and_profile(meta):
    eid = event_id('demo_climb')
    raw = encode_args(['float', 'float', 'int16_t'], [25.04, 3.0, -5])
    msg, desc, _ = meta.render(eid, raw)
    assert msg == 'Climbing to 25.0 m at 3.0 m/s'
    assert 'MIS_TAKEOFF_ALT' in desc and 'Developer' not in desc
    _, desc_dev, _ = meta.render(eid, raw, profile='dev')
    assert 'arg3=-5' in desc_dev


def test_metadata_bitfield(meta):
    eid = event_id('demo_sensor_fail')
    assert meta.render(eid, encode_args(['uint8_t'], [5]))[0] == 'Sensor failure: Gyro, Mag'
    assert meta.render(eid, encode_args(['uint8_t'], [0]))[0] == 'Sensor failure: none'


def test_metadata_unknown(meta):
    assert meta.render(0x01ABCDEF, bytes(40)) == (None, None, None)


def test_load_xz(tmp_path, meta):
    p = tmp_path / 'all_events.json.xz'
    with open(os.path.join(HERE, 'sample_events.json'), 'rb') as f:
        p.write_bytes(lzma.compress(f.read()))
    m2 = EventMetadata(load_json(str(p)))
    assert m2.events.keys() == meta.events.keys()


# ---------- 序號 ----------

class Rec:
    def __init__(self):
        self.sent = []

    def __call__(self, src, first, last):
        self.sent.append((first, last))


SRC = (1, 1)


def test_newer_wraps():
    assert newer(0, 65535)
    assert not newer(65535, 0)
    assert not newer(5, 5)


def test_in_order_and_duplicate():
    r = Rec()
    rx = EventReceiver(r)
    assert rx.on_event(SRC, 65525, 0.0) == 'new'
    assert rx.on_event(SRC, 65526, 0.0) == 'new'
    assert rx.on_event(SRC, 65526, 0.0) == 'dup'
    assert r.sent == []


def test_gap_across_wrap_requests_one_at_a_time():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event(SRC, 65534, 0.0)
    assert rx.on_event(SRC, 1, 0.0) == 'new'          # 掉了 65535、0
    assert r.sent == [(65535, 65535)]
    assert rx.on_event(SRC, 65535, 0.05) == 'late'
    assert r.sent[-1] == (0, 0)
    assert rx.on_event(SRC, 0, 0.06) == 'late'
    assert rx.sources[SRC].missing == []
    assert rx.on_event(SRC, 2, 0.07) == 'new'


def test_current_sequence_reveals_lost_tail():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event(SRC, 10, 0.0)
    rx.on_current_sequence(SRC, 12, 0, 1.0)
    assert rx.sources[SRC].missing == [11, 12]
    assert r.sent == [(11, 11)]


def test_reset_flag():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event(SRC, 500, 0.0)
    rx.on_current_sequence(SRC, 65525, RESET_FLAG, 1.0)
    assert rx.sources[SRC].latest == 65525 and r.sent == []
    assert rx.on_event(SRC, 65526, 1.1) == 'new'


def test_retry_then_give_up():
    r = Rec()
    rx = EventReceiver(r, retry_s=0.1, max_tries=3)
    rx.on_event(SRC, 1, 0.0)
    rx.on_event(SRC, 3, 0.0)                    # 缺 2
    for t in (0.05, 0.11, 0.22, 0.33):
        rx.tick(t)
    assert r.sent == [(2, 2)] * 3               # 送了 3 次
    assert rx.lost == 1 and rx.sources[SRC].missing == []


def test_error_response_drops_old():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event(SRC, 100, 0.0)
    rx.on_event(SRC, 130, 0.0)                  # 缺 101..129
    rx.on_error(SRC, 101, 110, 0.01)            # 對方只剩 110 以後的
    assert rx.lost == 9
    assert rx.sources[SRC].missing[0] == 110
    assert r.sent[-1] == (110, 110)


def test_reboot_detected_by_time_jump():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event(SRC, 200, 0.0, time_boot_ms=600_000)
    # 沒收到 RESET，但時間從 600 s 掉到 3 s：當成重開機，不要補要 201..65525
    assert rx.on_event(SRC, 65525, 1.0, time_boot_ms=3_000) == 'new'
    assert r.sent == []


def test_sources_are_independent():
    r = Rec()
    rx = EventReceiver(r)
    rx.on_event((1, 1), 5, 0.0)
    assert rx.on_event((1, 100), 900, 0.0) == 'new'
    assert r.sent == []


# ---------- 元件中繼資料 ----------

def test_mav_crc32():
    assert mav_crc32(b'') == 0
    assert mav_crc32(b'\x01') == 0x77073096       # 標準 CRC32 表的第 1 格
    data = os.urandom(1000)
    assert mav_crc32(data) == mav_crc32_fast(data)
    # 和 zlib.crc32 不同（zlib 進出各反相一次）
    assert mav_crc32(b'123456789') != zlib.crc32(b'123456789')
    assert zlib.crc32(b'123456789') == 0xCBF43926


def test_crc_by_lines_equals_whole_file():
    # generate_component_general.py 是一行一行累加的，結果和整個檔案一次算相同
    data = b'{"a": 1}\n{"b": 2}\nlast'
    crc = 0
    for line in data.splitlines(keepends=True):
        crc = mav_crc32(line, crc)
    assert crc == mav_crc32(data)


def test_parse_mftp_uri():
    assert parse_mftp_uri('mftp://etc/extras/component_general.json.xz') == \
        (None, 'etc/extras/component_general.json.xz')
    assert parse_mftp_uri('mftp://[;comp=154]params.json') == (154, 'params.json')
    assert parse_mftp_uri('https://px4-travis.s3.amazonaws.com/x.json.xz') is None


def test_read_maybe_xz():
    assert read_maybe_xz(lzma.compress(b'{}')) == b'{}'
    assert read_maybe_xz(b'{}') == b'{}'


def test_general_metadata_and_cache(tmp_path):
    doc = (b'{"metadataTypes": [{"fileCrc": 123, "type": 1, "uri": "mftp://etc/extras/parameters.json.xz",'
           b' "uriFallback": "https://example.com/parameters.json.xz"},'
           b' {"fileCrc": 456, "type": 4, "uri": "mftp://etc/extras/all_events.json.xz"}], "version": 1}')
    g = GeneralMetadata(doc)
    assert g.supported() == ['parameter', 'events']
    assert g.uris(1) == ['mftp://etc/extras/parameters.json.xz',
                         'https://example.com/parameters.json.xz']
    assert g.uris(5) == []
    c = MetadataCache(str(tmp_path))
    assert c.get(4, 456) is None
    c.put(4, 456, b'{}')
    assert c.get(4, 456) == b'{}'
    assert c.put(4, 0, b'{}') is None and c.get(4, 0) is None
