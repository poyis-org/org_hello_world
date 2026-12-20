#!/usr/bin/env python3
"""Compare odid_encode.py with opendroneid-core-c, byte for byte.

    ODID_HARNESS=./odid_harness python3 test_odid_encode.py     # 5 x 4000 random messages + edge cases
    python3 -m pytest test_odid_encode.py                        # hand-checked values only

Build the harness (see the workflow):
    gcc -O1 -I core-c/libopendroneid -I core-c/libmav2odid -I c_library_v2 \
        odid_harness.c core-c/libopendroneid/opendroneid.c core-c/libmav2odid/mav2odid.c -lm -o odid_harness
"""
import os
import random
import subprocess
import sys

import odid_encode as oe

UNKNOWN_LOC = dict(status=0, direction=36100, speed_horizontal=25500, speed_vertical=6300,
                   latitude=0, longitude=0, altitude_barometric=-1000.0, altitude_geodetic=-1000.0,
                   height_reference=0, height=-1000.0, horizontal_accuracy=0, vertical_accuracy=0,
                   barometer_accuracy=0, speed_accuracy=0, timestamp=float(0xFFFF), timestamp_accuracy=0)


# --- hand-checked values (no C needed) -------------------------------------------

def test_location_unknown_values():
    raw = oe.encode_location(UNKNOWN_LOC)
    assert len(raw) == 25
    assert raw[0] == 0x12                 # type 1 (Location), protocol version 2
    assert raw[1] == 0x03                 # status 0, EW flag (361 >= 180), speed multiplier flag
    assert raw[2] == 181                  # 361 - 180
    assert raw[3] == 255 and raw[4] == 126  # (255 - 63.75) / 0.75 = 255; 63 / 0.5 = 126
    assert raw[11:17] == bytes(6)         # -1000 m encodes as 0
    assert raw[21:23] == b"\xff\xff"      # unknown timestamp stays 0xFFFF


def test_speed_encoding():
    assert oe.enc_speed_h(10.0) == (40, 0)          # 0.25 m/s steps up to 63.75 m/s
    assert oe.enc_speed_h(63.75) == (255, 0)
    assert oe.enc_speed_h(100.0) == (48, 1)         # (100 - 63.75) / 0.75 = 48.33
    assert oe.enc_speed_v(-3.2) == -6               # 0.5 m/s steps, round half away from zero
    assert oe.enc_speed_v(1.25) == 3


def test_altitude_and_time():
    assert oe.enc_alt(-1000) == 0 and oe.enc_alt(0) == 2000 and oe.enc_alt(123.4) == 2247
    assert oe.enc_timestamp(1234.56) == 12346
    assert oe.enc_timestamp(0xFFFF) == 0xFFFF


def test_basic_id_and_pack():
    raw = oe.encode_basic_id(dict(id_type=1, ua_type=2, uas_id=b"1596A12345678901"))
    assert raw[:2] == bytes([0x02, 0x12]) and raw[2:18] == b"1596A12345678901" and raw[18:] == bytes(7)
    pack = oe.message_pack([raw, oe.encode_location(UNKNOWN_LOC)])
    assert pack[:3] == bytes([0xF2, 25, 2]) and len(pack) == 53


# --- random comparison against core-c -------------------------------------------

def rnd_text(r, n):
    k = r.randint(0, n)
    return bytes(r.choice(b"ABCDEFGHJKLMNPRSTUVWXYZ0123456789-") for _ in range(k))


def gen_location(r):
    pick = r.random()
    m = dict(UNKNOWN_LOC)
    m.update(status=r.randint(0, 4), height_reference=r.randint(0, 1),
             horizontal_accuracy=r.randint(0, 12), vertical_accuracy=r.randint(0, 6),
             barometer_accuracy=r.randint(0, 6), speed_accuracy=r.randint(0, 4),
             timestamp_accuracy=r.randint(0, 15))
    if pick > 0.1:
        m.update(direction=r.choice([r.randint(0, 35999), 36100, 18000, 17950, 35950]),
                 speed_horizontal=r.choice([r.randint(0, 25425), 25500, 6375, 6376, 12, 13]),
                 speed_vertical=r.choice([r.randint(-6200, 6200), 6300, 25, -25, 75]),
                 latitude=r.randint(-900000000, 900000000), longitude=r.randint(-1800000000, 1800000000),
                 altitude_barometric=oe.f32(r.uniform(-1000, 5000)),
                 altitude_geodetic=oe.f32(r.choice([r.uniform(-1000, 5000), -1000.0, 0.25, 0.75])),
                 height=oe.f32(r.uniform(-1000, 500)),
                 timestamp=oe.f32(r.choice([r.uniform(0, 3600), float(0xFFFF), 0.05, 0.15])))
    if pick > 0.97:   # some values outside the allowed ranges: both sides must refuse
        m["direction"] = r.choice([36050, 40000])
    return m


def line_for(kind, m):
    hx = lambda b: (b.hex() or "00")  # noqa: E731
    if kind == "B":
        return f"B {m['id_type']} {m['ua_type']} {hx(m['uas_id'])}"
    if kind == "L":
        return ("L {status} {direction} {speed_horizontal} {speed_vertical} {latitude} {longitude} "
                "{altitude_barometric:.9g} {altitude_geodetic:.9g} {height_reference} {height:.9g} "
                "{horizontal_accuracy} {vertical_accuracy} {barometer_accuracy} {speed_accuracy} "
                "{timestamp:.9g} {timestamp_accuracy}").format(**m)
    if kind == "S":
        return f"S {m['description_type']} {hx(m['description'])}"
    if kind == "Y":
        return ("Y {operator_location_type} {classification_type} {operator_latitude} {operator_longitude} "
                "{area_count} {area_radius} {area_ceiling:.9g} {area_floor:.9g} {category_eu} {class_eu} "
                "{operator_altitude_geo:.9g} {timestamp}").format(**m)
    return f"O {m['operator_id_type']} {hx(m['operator_id'])}"


def gen(kind, r):
    if kind == "B":
        return dict(id_type=r.randint(0, 4), ua_type=r.randint(0, 15), uas_id=rnd_text(r, 20))
    if kind == "L":
        return gen_location(r)
    if kind == "S":
        return dict(description_type=r.randint(0, 2), description=rnd_text(r, 23))
    if kind == "Y":
        return dict(operator_location_type=r.randint(0, 2), classification_type=r.randint(0, 1),
                    operator_latitude=r.randint(-900000000, 900000000),
                    operator_longitude=r.randint(-1800000000, 1800000000),
                    area_count=r.randint(1, 100), area_radius=r.choice([0, r.randint(0, 2550), 2551]),
                    area_ceiling=oe.f32(r.choice([-1000.0, r.uniform(-1000, 3000)])),
                    area_floor=oe.f32(r.choice([-1000.0, r.uniform(-1000, 3000)])),
                    category_eu=r.randint(0, 3), class_eu=r.randint(0, 7),
                    operator_altitude_geo=oe.f32(r.uniform(-1000, 3000)), timestamp=r.randint(0, 2**32 - 1))
    return dict(operator_id_type=0, operator_id=rnd_text(r, 20))


ENC = {"B": oe.encode_basic_id, "L": oe.encode_location, "S": oe.encode_self_id,
       "Y": oe.encode_system, "O": oe.encode_operator_id}


def compare_with_core_c(harness, n=4000, seed=2063):
    r = random.Random(seed)
    cases = [(k, gen(k, r)) for k in "BLSYO" for _ in range(n)]
    proc = subprocess.run([harness], input="\n".join(line_for(k, m) for k, m in cases) + "\n",
                          capture_output=True, text=True, check=True)
    results = proc.stdout.split()
    assert len(results) == len(cases), (len(results), len(cases))
    bad = 0
    count = {k: [0, 0] for k in "BLSYO"}
    for (k, m), ref in zip(cases, results):
        try:
            mine = ENC[k](m).hex()
        except ValueError:
            mine = "FAIL"
        count[k][0] += 1
        count[k][1] += ref == "FAIL"
        if mine != ref:
            bad += 1
            if bad <= 10:
                print(f"MISMATCH {k}: {line_for(k, m)}\n   core-c {ref}\n   python {mine}")
    for k, (total, fails) in count.items():
        print(f"{k}: {total} messages, {fails} refused by both")
    print(f"{len(cases) - bad}/{len(cases)} identical")
    return bad == 0


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    harness = os.environ.get("ODID_HARNESS")
    if harness:
        sys.exit(0 if compare_with_core_c(harness) else 1)
