"""compmeta.py：元件中繼資料（Component Metadata）的純計算部分。

- mav_crc32()：PX4 generate_component_general.py 用的 CRC32（初值 0、結尾不反相，和 zlib.crc32 不同）
- parse_mftp_uri()：拆 mftp://[;comp=N]路徑
- GeneralMetadata：讀 component_general.json，列出支援哪些類型、主要與備用網址
- MetadataCache：用 CRC 決定要不要重新下載
"""
import json
import lzma
import os
import re
import zlib

COMP_METADATA_TYPE = {0: 'general', 1: 'parameter', 2: 'commands',
                      3: 'peripherals', 4: 'events', 5: 'actuators'}


def _table():
    t = []
    for i in range(256):
        k = i
        for _ in range(8):
            k = (k >> 1) ^ 0xEDB88320 if k & 1 else k >> 1
        t.append(k)
    return t


_T = _table()


def mav_crc32(data, crc=0):
    for b in data:
        crc = (crc >> 8) ^ _T[(crc ^ b) & 0xFF]
    return crc


def mav_crc32_fast(data, crc=0):
    """同一個 CRC，用 zlib 加速：zlib 進出各反相一次，先反相回去就抵消了。"""
    return (~zlib.crc32(data, crc ^ 0xFFFFFFFF)) & 0xFFFFFFFF


_MFTP = re.compile(r'^mftp://(?:\[;comp=(\d+)\])?(.*)$')


def parse_mftp_uri(uri):
    """回傳 (元件編號或 None, 路徑)；不是 mftp 網址回傳 None。"""
    m = _MFTP.match(uri)
    if not m:
        return None
    comp = int(m.group(1)) if m.group(1) else None
    return comp, m.group(2)


def read_maybe_xz(data):
    """data 是下載回來的 bytes；.xz 開頭是 FD 37 7A 58 5A 00。"""
    if data[:6] == b'\xfd7zXZ\x00':
        return lzma.decompress(data)
    return data


class GeneralMetadata:
    def __init__(self, raw_json_bytes):
        self.raw = raw_json_bytes
        self.doc = json.loads(raw_json_bytes)
        self.types = {e['type']: e for e in self.doc.get('metadataTypes', [])}

    def supported(self):
        return [COMP_METADATA_TYPE.get(t, str(t)) for t in sorted(self.types)]

    def entry(self, type_id):
        return self.types.get(type_id)

    def uris(self, type_id):
        """依序回傳要試的網址：先主要、再備用。"""
        e = self.types.get(type_id)
        if not e:
            return []
        return [u for u in (e.get('uri'), e.get('uriFallback')) if u]


class MetadataCache:
    """以 CRC 為鍵存檔，CRC 為 0 或沒有就不快取（QGC 的做法也是 CRC 無效就不進快取）。"""

    def __init__(self, root):
        self.root = root
        os.makedirs(root, exist_ok=True)

    def _path(self, type_id, crc):
        return os.path.join(self.root, f'{crc:08x}_{type_id:02d}.json')

    def get(self, type_id, crc):
        if not crc:
            return None
        p = self._path(type_id, crc)
        if os.path.exists(p):
            with open(p, 'rb') as f:
                return f.read()
        return None

    def put(self, type_id, crc, data):
        if not crc:
            return None
        p = self._path(type_id, crc)
        with open(p, 'wb') as f:
            f.write(data)
        return p
