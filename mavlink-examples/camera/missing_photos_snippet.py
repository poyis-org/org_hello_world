from pymavlink import mavutil

C = mavutil.mavlink


def request_missing(master, cam_comp, got, expected_count):
    """把 0..expected_count-1 裡沒收到的照片訊息要回來（沒有實測）
    got 是 {image_index: CAMERA_IMAGE_CAPTURED} 的字典"""
    for idx in range(expected_count):
        if idx in got:
            continue
        master.mav.command_long_send(
            master.target_system, cam_comp, C.MAV_CMD_REQUEST_MESSAGE, 0,
            C.MAVLINK_MSG_ID_CAMERA_IMAGE_CAPTURED, idx, 0, 0, 0, 0, 0)
        msg = master.recv_match(type="CAMERA_IMAGE_CAPTURED", blocking=True, timeout=1)
        if msg and msg.image_index == idx:
            got[idx] = msg
