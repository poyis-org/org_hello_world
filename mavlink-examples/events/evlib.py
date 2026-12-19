"""evlib.py：PX4 事件介面的純計算部分（不需要 pymavlink）。

- event_id()：照 PX4 v1.17.0 events.h 的算法，從事件名稱算出 32 位元 ID
- split_id() / split_log_levels()：拆 ID 和 log_levels
- decode_args()：把 EVENT.arguments 依型別清單解開（小端、無填充）
- EventMetadata：讀 all_events.json(.xz) 或 common.json，查 ID、套用文字
"""
import json
import lzma
import re
import struct

# ---------- ID ----------

FNV_OFFSET = 0x811C9DC5
FNV_PRIME = 0x01000193


def fnv1a32(text):
    h = FNV_OFFSET
    for b in text.encode():
        h = ((h ^ b) * FNV_PRIME) & 0xFFFFFFFF
    return h


def event_id(name, component_id=1):
    """高 8 位是命名空間的元件編號（PX4 = 1），低 24 位是名稱雜湊。"""
    return ((component_id & 0xFF) << 24) | (fnv1a32(name) & 0xFFFFFF)


def split_id(eid):
    return eid >> 24, eid & 0xFFFFFF


# ---------- 等級 ----------

LEVELS = ['Emergency', 'Alert', 'Critical', 'Error', 'Warning',
          'Notice', 'Info', 'Debug', 'Protocol', 'Disabled']


def level_name(v):
    return LEVELS[v] if 0 <= v < len(LEVELS) else f'?{v}'


def split_log_levels(b):
    """回傳 (external, internal)：低 4 位給使用者看，高 4 位寫進日誌。"""
    return b & 0x0F, (b >> 4) & 0x0F


# ---------- 引數 ----------

BASE_FMT = {'uint8_t': 'B', 'int8_t': 'b', 'uint16_t': 'H', 'int16_t': 'h',
            'uint32_t': 'I', 'int32_t': 'i', 'uint64_t': 'Q', 'int64_t': 'q',
            'float': 'f'}


def decode_args(types, raw):
    """types 是基本型別名稱的清單；raw 是 bytes 或 0..255 的整數清單。"""
    raw = bytes(raw)
    out, pos = [], 0
    for t in types:
        f = '<' + BASE_FMT[t]
        n = struct.calcsize(f)
        if pos + n > len(raw):
            raise ValueError(f'引數不夠長：需要 {pos + n} B，只有 {len(raw)} B')
        out.append(struct.unpack_from(f, raw, pos)[0])
        pos += n
    return out


def encode_args(types, values, size=40):
    """decode_args 的反向，測試和假資料用。"""
    data = b''.join(struct.pack('<' + BASE_FMT[t], v) for t, v in zip(types, values))
    if len(data) > size:
        raise ValueError('引數超過欄位長度')
    return data + bytes(size - len(data))


# ---------- 文字 ----------

UNITS = {'m': ' m', 'm_v': ' m', 'm^2': ' m²', 'm/s': ' m/s', 'C': ' °C'}
_PLACEHOLDER = re.compile(r'\{(\d+)(?::\.(\d+))?([a-zA-Z_/^0-9]*)\}')


def _profile_ok(attr, profile):
    neg = attr.startswith('!')
    name = attr[1:] if neg else attr
    return (name == profile) != neg


def render_text(text, values, profile='normal'):
    """套用占位符和標籤，回傳純文字。values 已經是要顯示的值（列舉已換成文字）。"""
    # 先把跳脫字元換成暫存符號，避免被當成標籤或占位符
    text = text.replace('\\\\', '\x00').replace('\\<', '\x01').replace('\\{', '\x02')
    text = re.sub(r'<profile name="([^"]*)">(.*?)</profile>',
                  lambda m: m.group(2) if _profile_ok(m.group(1), profile) else '',
                  text, flags=re.S)
    text = re.sub(r'<a href="([^"]*)">(.*?)</a>', r'\2 (\1)', text, flags=re.S)
    text = re.sub(r'<a>(.*?)</a>', r'\1', text, flags=re.S)
    text = re.sub(r'<param>(.*?)</param>', r'\1', text, flags=re.S)

    def sub(m):
        idx = int(m.group(1)) - 1
        if not 0 <= idx < len(values):
            return m.group(0)
        v = values[idx]
        if m.group(2) is not None and isinstance(v, float):
            s = f'{v:.{int(m.group(2))}f}'
        else:
            s = str(v)
        return s + UNITS.get(m.group(3), m.group(3))

    text = _PLACEHOLDER.sub(sub, text)
    return text.replace('\x00', '\\').replace('\x01', '<').replace('\x02', '{')


# ---------- 中繼資料 ----------

def load_json(path):
    opener = lzma.open if str(path).endswith('.xz') else open
    with opener(path, 'rt', encoding='utf-8') as f:
        return json.load(f)


class EventMetadata:
    """把一或多份 libevents 格式的 JSON 合併成「ID → 定義」的表。"""

    def __init__(self, *docs):
        self.events = {}      # id -> dict(name, message, description, arguments, group, ns)
        self.enums = {}       # (ns, 名稱) -> enum dict
        for d in docs:
            self.add(d)

    def add(self, doc):
        for comp, c in doc.get('components', {}).items():
            comp_id = int(comp)
            ns = c.get('namespace', comp)
            for name, e in c.get('enums', {}).items():
                self.enums[(ns, name)] = e
            for group, g in c.get('event_groups', {}).items():
                for sub, ev in g.get('events', {}).items():
                    eid = (comp_id << 24) | int(sub)
                    self.events[eid] = dict(ev, group=group, ns=ns)

    def _find_enum(self, ns, type_name):
        if '::' in type_name:                  # 例如 common::calibration_type_t
            ns, type_name = type_name.split('::', 1)
        return self.enums.get((ns, type_name)) or self.enums.get(('common', type_name))

    def base_types(self, ev):
        """把引數型別換成基本整數型別（列舉看它底下的 type）。"""
        out = []
        for a in ev.get('arguments', []):
            t = a['type']
            if t in BASE_FMT:
                out.append(t)
            else:
                e = self._find_enum(ev['ns'], t)
                if e is None:
                    raise KeyError(f'找不到列舉 {t}')
                out.append(e['type'])
        return out

    def _display(self, ev, arg, value):
        t = arg['type']
        if t in BASE_FMT:
            return value
        e = self._find_enum(ev['ns'], t)
        entries = e.get('entries', {})

        def label(k):
            ent = entries.get(str(k), {})
            return ent.get('description') or ent.get('name') or str(k)

        if e.get('is_bitfield'):
            bits = [label(int(k)) for k in entries if int(k) and value & int(k)]
            return ', '.join(bits) if bits else label(0)
        return label(value)

    def render(self, eid, raw_args, profile='normal'):
        """回傳 (message, description, group)；查不到 ID 時 message 是 None。"""
        ev = self.events.get(eid)
        if ev is None:
            return None, None, None
        vals = decode_args(self.base_types(ev), raw_args)
        shown = [self._display(ev, a, v) for a, v in zip(ev.get('arguments', []), vals)]
        msg = render_text(ev.get('message', ''), shown, profile)
        desc = render_text(ev.get('description', ''), shown, profile)
        return msg, desc, ev['group']
