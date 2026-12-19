from pyulog import ULog

ulog = ULog('log_3.ulg', ['vehicle_attitude', 'battery_status'])  # 只解析這兩個 topic

# 1. 這份日誌裡有哪些資料
for d in ulog.data_list:
    print(f'{d.name:20s} 第 {d.multi_id} 份  {len(d.data["timestamp"])} 筆')

# 2. 取出姿態四元數，時間換成秒
att = ulog.get_dataset('vehicle_attitude')
t = (att.data['timestamp'] - att.data['timestamp'][0]) / 1e6
print(f'姿態記了 {t[-1]:.1f} 秒，平均 {len(t) / t[-1]:.0f} Hz')

# 3. 起飛時的參數和飛控印出的訊息
print('SDLOG_MODE =', ulog.initial_parameters.get('SDLOG_MODE'))
for m in ulog.logged_messages[:10]:
    print(m.log_level_str(), m.message)
