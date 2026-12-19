import time
from pymavlink import mavutil

M = mavutil.mavlink

master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14540', source_system=255, source_component=191)
master.wait_heartbeat()


def command(cmd, p1=0):
    master.mav.command_long_send(master.target_system, master.target_component,
                                 cmd, 0, p1, 0, 0, 0, 0, 0, 0)
    ack = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
    return ack.result if ack and ack.command == cmd else None


print('開始串流：', command(M.MAV_CMD_LOGGING_START, 0))   # param1 = 0：ULog 格式

expected = None          # 下一則該是哪個 sequence
lost = 0
next_hb = 0
with open('stream.ulg', 'wb') as f:
    try:
        while True:
            if time.time() > next_hb:                    # 一秒一次心跳，讓飛控知道我們還在
                master.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                next_hb = time.time() + 1
            msg = master.recv_match(type=['LOGGING_DATA', 'LOGGING_DATA_ACKED'],
                                    blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.get_type() == 'LOGGING_DATA_ACKED':   # 檔頭和定義：一定要回 ACK
                master.mav.logging_ack_send(master.target_system, master.target_component,
                                            msg.sequence)
            data = bytes(msg.data[:msg.length])
            if expected is not None and msg.sequence != expected:
                lost += (msg.sequence - expected) & 0xFFFF
                # 前面掉了：這一包開頭是上一則訊息的尾巴，跳到第一則完整訊息
                if msg.first_message_offset == 255:      # 這一包裡沒有訊息的開頭
                    expected = (msg.sequence + 1) & 0xFFFF
                    continue
                data = data[msg.first_message_offset:]
            f.write(data)
            expected = (msg.sequence + 1) & 0xFFFF
    except KeyboardInterrupt:
        pass

print('停止串流：', command(M.MAV_CMD_LOGGING_STOP))
print(f'掉了 {lost} 包')
