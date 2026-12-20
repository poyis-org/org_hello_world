#!/usr/bin/env python3
"""Turn OPEN_DRONE_ID_* MAVLink fields into the 25-byte messages a Remote ID
transmitter actually broadcasts (ASTM F3411 / ASD-STAN prEN 4709-002).

The MAVLink messages carry plain units (cm/s, degE7, metres as float); the radio
messages are packed into 25 bytes each. This module mirrors what
opendroneid-core-c does (libmav2odid m2o_* followed by libopendroneid encode*),
including its float32 arithmetic, so test_odid_encode.py can compare the two
byte for byte.

Every encode_* function takes a dict (or any object with the MAVLink field
names as attributes) and returns 25 bytes, or raises ValueError where
core-c would return ODID_FAIL.
"""
import math
import struct

MESSAGE_SIZE = 25
PROTO_VERSION = 2
TYPE_BASIC_ID, TYPE_LOCATION, TYPE_AUTH, TYPE_SELF_ID, TYPE_SYSTEM, TYPE_OPERATOR_ID = range(6)
TYPE_PACKED = 0xF


def f32(x):
    """Round a Python float to IEEE float32, like a C `float` variable."""
    return struct.unpack("<f", struct.pack("<f", x))[0]


def c_round(x):
    """C round()/roundf(): halves go away from zero (Python's round() does not)."""
    return int(math.floor(x + 0.5)) if x >= 0 else -int(math.floor(-x + 0.5))


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def _get(msg, name):
    return msg[name] if isinstance(msg, dict) else getattr(msg, name)


def _text(value, size):
    """MAVLink char[]/uint8[] field as exactly `size` bytes (strncpy semantics)."""
    if isinstance(value, str):
        value = value.encode("latin-1")
    elif isinstance(value, (list, tuple)):
        value = bytes(value)
    value = bytes(value).split(b"\0", 1)[0][:size]
    return value + b"\0" * (size - len(value))


def _header(msg_type):
    return (msg_type << 4) | PROTO_VERSION


# --- field encoders, same formulas as libopendroneid/opendroneid.c -------------

def enc_direction(deg):
    d = c_round(deg) & 0xFFFFFFFF  # (unsigned int) roundf(...)
    if d == 360:
        d = 0
    if d < 180:
        return d, 0
    return clamp(d - 180, 0, 255), 1


def enc_speed_h(speed):
    if speed <= 255 * 0.25:
        return c_round(f32(speed / f32(0.25))), 0
    big = c_round(f32(f32(speed - f32(255 * 0.25)) / f32(0.75)))
    return clamp(big, 0, 255), 1


def enc_speed_v(speed):
    return clamp(c_round(f32(speed / f32(0.5))), -128, 127)


def enc_latlon(deg):
    return clamp(c_round(deg * 10000000), -1800000000, 1800000000)


def enc_alt(metres):
    return clamp(c_round(f32(f32(metres + 1000.0) / f32(0.5))), 0, 0xFFFF)


def enc_timestamp(seconds):
    if seconds == 0xFFFF:
        return 0xFFFF
    return clamp(c_round(f32(seconds * 10)), 0, 3600 * 10)


# --- whole messages ------------------------------------------------------------

def encode_basic_id(m):
    id_type, ua_type = _get(m, "id_type"), _get(m, "ua_type")
    if not (0 <= id_type <= 15 and 0 <= ua_type <= 15):
        raise ValueError("id_type/ua_type out of range")
    uas = _get(m, "uas_id")
    if id_type in (1, 2):           # serial number, CAA registration: text, strncpy
        uas_b = _text(uas, 20)
    else:                           # UUID, session id: raw 20 bytes
        uas_b = (bytes(uas) if not isinstance(uas, str) else uas.encode("latin-1"))[:20].ljust(20, b"\0")
    return bytes([_header(TYPE_BASIC_ID), (id_type << 4) | ua_type]) + uas_b + b"\0" * 3


def encode_location(m):
    status = _get(m, "status")
    direction = f32(f32(_get(m, "direction")) / 100)
    speed_h = f32(f32(_get(m, "speed_horizontal")) / 100)
    speed_v = f32(f32(_get(m, "speed_vertical")) / 100)
    lat = _get(m, "latitude") / 1e7
    lon = _get(m, "longitude") / 1e7
    alt_baro = f32(_get(m, "altitude_barometric"))
    alt_geo = f32(_get(m, "altitude_geodetic"))
    height = f32(_get(m, "height"))
    height_ref = _get(m, "height_reference")
    ts = f32(_get(m, "timestamp"))
    accs = [_get(m, k) for k in ("horizontal_accuracy", "vertical_accuracy", "barometer_accuracy",
                                  "speed_accuracy", "timestamp_accuracy")]

    if not (0 <= status <= 15 and 0 <= height_ref <= 1 and all(0 <= a <= 15 for a in accs)):
        raise ValueError("enum field out of range")
    if direction < 0 or direction > 361 or 360 < direction < 361:
        raise ValueError("direction")
    if speed_h < 0 or speed_h > 255 or f32(254.25) < speed_h < 255:
        raise ValueError("speed_horizontal")
    if speed_v < -62 or speed_v > 63 or 62 < speed_v < 63:
        raise ValueError("speed_vertical")
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("lat/lon")
    for a in (alt_baro, alt_geo, height):
        if a < -1000 or a > f32(31767.5):
            raise ValueError("altitude")
    if ts < 0 or (ts > 3600 and ts != 0xFFFF):
        raise ValueError("timestamp")

    d, ew = enc_direction(direction)
    sh, mult = enc_speed_h(speed_h)
    h_acc, v_acc, b_acc, s_acc, t_acc = accs
    flags = (status << 4) | (height_ref << 2) | (ew << 1) | mult
    return struct.pack("<BBBBbiiHHHBBHBB",
                       _header(TYPE_LOCATION), flags, d, sh, enc_speed_v(speed_v),
                       enc_latlon(lat), enc_latlon(lon),
                       enc_alt(alt_baro), enc_alt(alt_geo), enc_alt(height),
                       (v_acc << 4) | h_acc, (b_acc << 4) | s_acc,
                       enc_timestamp(ts), t_acc & 0x0F, 0)


def encode_self_id(m):
    return bytes([_header(TYPE_SELF_ID), _get(m, "description_type") & 0xFF]) + _text(_get(m, "description"), 23)


def encode_system(m):
    loc_type, cls = _get(m, "operator_location_type"), _get(m, "classification_type")
    cat, klass = _get(m, "category_eu"), _get(m, "class_eu")
    lat, lon = _get(m, "operator_latitude") / 1e7, _get(m, "operator_longitude") / 1e7
    radius = _get(m, "area_radius")
    ceil_, floor_, alt = (f32(_get(m, k)) for k in ("area_ceiling", "area_floor", "operator_altitude_geo"))
    if not (0 <= loc_type <= 3 and 0 <= cls <= 7 and 0 <= cat <= 15 and 0 <= klass <= 15):
        raise ValueError("enum field out of range")
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("operator lat/lon")
    if radius > 2550:
        raise ValueError("area_radius")
    for a in (ceil_, floor_, alt):
        if a < -1000 or a > f32(31767.5):
            raise ValueError("altitude")
    return struct.pack("<BBiiHBHHBHIB",
                       _header(TYPE_SYSTEM), (cls << 2) | loc_type,
                       enc_latlon(lat), enc_latlon(lon),
                       _get(m, "area_count") & 0xFFFF, clamp(radius // 10, 0, 255),
                       enc_alt(ceil_), enc_alt(floor_), (cat << 4) | klass,
                       enc_alt(alt), _get(m, "timestamp") & 0xFFFFFFFF, 0)


def encode_operator_id(m):
    return (bytes([_header(TYPE_OPERATOR_ID), _get(m, "operator_id_type") & 0xFF])
            + _text(_get(m, "operator_id"), 20) + b"\0" * 3)


def message_pack(encoded):
    """A message pack (what Bluetooth 5 / Wi-Fi beacon / NaN carry): up to 9 messages."""
    if not 1 <= len(encoded) <= 9 or any(len(e) != MESSAGE_SIZE for e in encoded):
        raise ValueError("1 to 9 messages of 25 bytes")
    return bytes([_header(TYPE_PACKED), MESSAGE_SIZE, len(encoded)]) + b"".join(encoded)


ENCODERS = {
    "OPEN_DRONE_ID_BASIC_ID": encode_basic_id,
    "OPEN_DRONE_ID_LOCATION": encode_location,
    "OPEN_DRONE_ID_SELF_ID": encode_self_id,
    "OPEN_DRONE_ID_SYSTEM": encode_system,
    "OPEN_DRONE_ID_OPERATOR_ID": encode_operator_id,
}


def describe(raw):
    """One line per 25-byte message, decoded back for printing."""
    t = raw[0] >> 4
    if t == TYPE_BASIC_ID:
        return f"BasicID id_type={raw[1] >> 4} ua_type={raw[1] & 15} id={raw[2:22].rstrip(bytes(1)).decode('latin-1')!r}"
    if t == TYPE_LOCATION:
        (_, flags, d, sh, sv, lat, lon, ab, ag, h, _, _, ts, _, _) = struct.unpack("<BBBBbiiHHHBBHBB", raw)
        direction = d + 180 * ((flags >> 1) & 1)
        speed = sh * 0.25 if not flags & 1 else 63.75 + sh * 0.75
        return (f"Location status={flags >> 4} dir={direction} speed={speed:.2f} m/s vs={sv * 0.5:.1f} "
                f"lat={lat / 1e7:.7f} lon={lon / 1e7:.7f} geo={ag * 0.5 - 1000:.1f} m "
                f"height={h * 0.5 - 1000:.1f} m ts={'unknown' if ts == 0xFFFF else ts / 10}")
    if t == TYPE_SELF_ID:
        return f"SelfID type={raw[1]} text={raw[2:].rstrip(bytes(1)).decode('latin-1')!r}"
    if t == TYPE_SYSTEM:
        (_, b1, lat, lon, cnt, rad, _, _, ce, alt, ts, _) = struct.unpack("<BBiiHBHHBHIB", raw)
        return (f"System loc_type={b1 & 3} class_type={(b1 >> 2) & 7} op_lat={lat / 1e7:.7f} "
                f"op_lon={lon / 1e7:.7f} op_alt={alt * 0.5 - 1000:.1f} m ts={ts}")
    if t == TYPE_OPERATOR_ID:
        return f"OperatorID type={raw[1]} id={raw[2:22].rstrip(bytes(1)).decode('latin-1')!r}"
    return f"type {t}"
