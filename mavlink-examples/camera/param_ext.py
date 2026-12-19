import struct
from pymavlink import mavutil

C = mavutil.mavlink
PACK = {  # MAV_PARAM_EXT_TYPE → struct 格式
    C.MAV_PARAM_EXT_TYPE_UINT8: "<B", C.MAV_PARAM_EXT_TYPE_INT8: "<b",
    C.MAV_PARAM_EXT_TYPE_UINT16: "<H", C.MAV_PARAM_EXT_TYPE_INT16: "<h",
    C.MAV_PARAM_EXT_TYPE_UINT32: "<I", C.MAV_PARAM_EXT_TYPE_INT32: "<i",
    C.MAV_PARAM_EXT_TYPE_UINT64: "<Q", C.MAV_PARAM_EXT_TYPE_INT64: "<q",
    C.MAV_PARAM_EXT_TYPE_REAL32: "<f", C.MAV_PARAM_EXT_TYPE_REAL64: "<d",
}


def raw_bytes(v):
    """pymavlink 可能把 char[128] 解成 str，統一轉回 bytes"""
    return v.encode("latin-1") if isinstance(v, str) else bytes(v)


def decode(msg):
    raw = raw_bytes(msg.param_value).ljust(128, b"\0")
    fmt = PACK.get(msg.param_type)
    return struct.unpack_from(fmt, raw)[0] if fmt else raw.rstrip(b"\0").decode()


def read_all(master, cam):
    master.mav.param_ext_request_list_send(master.target_system, cam)
    params = {}
    while True:
        m = master.recv_match(type="PARAM_EXT_VALUE", blocking=True, timeout=2)
        if m is None:
            break
        params[m.param_id] = (decode(m), m.param_type)
        if len(params) >= m.param_count:
            break
    return params


def set_param(master, cam, name, value, ptype):
    fmt = PACK.get(ptype)
    raw = struct.pack(fmt, value) if fmt else str(value).encode()
    master.mav.param_ext_set_send(master.target_system, cam,
                                  name.encode(), raw.ljust(128, b"\0"), ptype)
    ack = master.recv_match(type="PARAM_EXT_ACK", blocking=True, timeout=3)
    return ack.param_result if ack else None   # 0 = PARAM_ACK_ACCEPTED


# 用法：set_param(master, 100, "CAM_WBMODE", 1, C.MAV_PARAM_EXT_TYPE_UINT32)
