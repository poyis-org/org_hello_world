pos = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
master.mav.command_int_send(
    master.target_system, master.target_component,
    M.MAV_FRAME_GLOBAL,                     # z 用海拔
    M.MAV_CMD_DO_REPOSITION,
    0, 0,                                   # current、autocontinue：填 0
    -1,                                     # p1 速度：-1 用預設
    M.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,  # p2：順便切到能執行的模式
    0, NAN,                                 # p3 保留；p4 機頭方向，NaN 不變
    pos.lat + 900,                          # x：緯度 × 10⁷
    pos.lon,                                # y：經度 × 10⁷
    pos.alt / 1000)                         # z：海拔（公尺），維持現在高度
print(master.recv_match(type='COMMAND_ACK', blocking=True, timeout=1))
time.sleep(10)
