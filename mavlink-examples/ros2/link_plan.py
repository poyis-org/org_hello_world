#!/usr/bin/env python3
"""檢查「MAVLink 和 uXRCE-DDS 同時用」的配置有沒有互相打架。

用法：
  python3 link_plan.py check plan.json
  python3 link_plan.py ip 192.168.1.2          # 算 UXRCE_DDS_AG_IP 要填的整數
  python3 link_plan.py ip -r -1062731518       # 反過來

plan.json 的格式見同資料夾的 plan_example.json。每台飛機寫它的參數和用途，
companion 寫機上電腦那邊的設定。檢查項目都在 check() 裡，每一條都標了依據。
只做靜態檢查，不連飛控。
"""
import json
import sys

from px4ros import ip_to_param, namespace_for, param_to_ip

ERROR, WARN, INFO = 'ERROR', 'WARN', 'INFO'

# v1.17.0 參數預設值（module.yaml / mavlink_params.c / Tools/serial/generate_config.py）
DEFAULTS = {
    'MAV_0_CONFIG': 'TELEM1',
    'MAV_1_CONFIG': '',            # v1.17.0 預設停用（module.yaml 註解：省 RAM）
    'MAV_2_CONFIG': '',
    'UXRCE_DDS_CFG': '',           # 實機預設不啟用；SITL 由 rcS 直接用 UDP 啟動
    'UXRCE_DDS_KEY': 1,
    'UXRCE_DDS_DOM_ID': 0,
    'UXRCE_DDS_PRT': 8888,
    'UXRCE_DDS_AG_IP': 2130706433,
    'UXRCE_DDS_NS_IDX': -1,
    'MAV_SYS_ID': 1,
    'MAV_FWDEXTSP': 1,
}
DEFAULT_BAUD = {'TELEM1': 57600, 'TELEM2': 921600, 'TELEM3': 57600, 'TELEM4': 57600}
SETPOINT_USERS = ('mavlink_setpoints', 'dds_setpoints')


def _p(vehicle, name):
    return vehicle.get('params', {}).get(name, DEFAULTS.get(name))


def check(plan):
    out = []

    def add(level, where, msg):
        out.append((level, where, msg))

    comp = plan.get('companion', {})
    ros_domain = comp.get('ros_domain_id', 0)
    agents = comp.get('agents', [])          # [{"transport": "udp", "port": 8888} 或 {"transport": "serial", "device": ...}]
    host_udp = comp.get('udp_ports_in_use', [])  # 機上電腦其他程式已占用的 UDP 埠（mavlink-router、MAVROS...）

    # 機上電腦：Agent 的 UDP 埠不能和其他程式撞
    for a in agents:
        if a.get('transport') == 'udp' and a.get('port') in host_udp:
            add(ERROR, 'companion', f"Agent 的 UDP {a['port']} 已被其他程式占用")

    seen_sysid, seen_ns, seen_key = {}, {}, {}
    for v in plan.get('vehicles', []):
        name = v.get('name', '?')
        cfg = {k: _p(v, k) for k in ('MAV_0_CONFIG', 'MAV_1_CONFIG', 'MAV_2_CONFIG', 'UXRCE_DDS_CFG')}
        uses = v.get('uses', {})

        # 1. 一個序列埠只能給一個功能（PX4 的 serial_config 機制）
        owners = {}
        for param, port in cfg.items():
            if port and port != 'Ethernet':
                owners.setdefault(port, []).append(param)
        for port, params in owners.items():
            if len(params) > 1:
                add(ERROR, name, f"{port} 同時被 {'、'.join(params)} 使用，一個序列埠只能給一個")

        dds_port = cfg['UXRCE_DDS_CFG']
        if uses.get('dds') and not dds_port and not v.get('sitl'):
            add(ERROR, name, 'uses.dds 為真但 UXRCE_DDS_CFG 沒設；實機上 uXRCE-DDS 客戶端不會自己啟動')

        # 2. 序列埠鮑率
        if dds_port and dds_port.startswith('TELEM'):
            baud = v.get('params', {}).get(f'SER_TEL{dds_port[-1]}_BAUD', DEFAULT_BAUD.get(dds_port))
            if baud and baud < 460800:
                add(WARN, name, f'{dds_port} 鮑率 {baud} 偏低；uXRCE-DDS 預設主題就有好幾個 50～100 Hz')

        # 3. Ethernet：Agent 位址
        if dds_port == 'Ethernet':
            ip = param_to_ip(_p(v, 'UXRCE_DDS_AG_IP'))
            want = comp.get('ip')
            if want and ip != want:
                add(ERROR, name, f'UXRCE_DDS_AG_IP 解出來是 {ip}，機上電腦是 {want}'
                    f'（應填 {ip_to_param(want)}）')
            port = _p(v, 'UXRCE_DDS_PRT')
            if agents and not any(a.get('transport') == 'udp' and a.get('port') == port for a in agents):
                add(ERROR, name, f'UXRCE_DDS_PRT={port}，但沒有 Agent 在這個 UDP 埠上聽')

        # 4. Domain ID 要和 ROS_DOMAIN_ID 一致
        if uses.get('dds') and _p(v, 'UXRCE_DDS_DOM_ID') != ros_domain:
            add(ERROR, name, f"UXRCE_DDS_DOM_ID={_p(v, 'UXRCE_DDS_DOM_ID')}，"
                f'機上電腦的 ROS_DOMAIN_ID={ros_domain}，ROS 2 會看不到主題')

        # 5. 同一件事只走一條路：offboard 目標點
        if all(uses.get(k) for k in SETPOINT_USERS):
            if _p(v, 'MAV_FWDEXTSP'):
                add(ERROR, name, 'MAVLink 和 DDS 都在送 offboard 目標點，兩邊寫進同一個 uORB 主題'
                    '（offboard_control_mode、trajectory_setpoint），後寫的蓋掉先寫的；'
                    '留一條，或把 MAV_FWDEXTSP 設 0 讓 MAVLink 那邊不轉送目標點')
            else:
                add(WARN, name, 'MAV_FWDEXTSP=0：MAVLink 送來的目標點會被丟掉（對所有 MAVLink 連線都生效）')
        elif uses.get('dds_setpoints') and uses.get('mavros') and _p(v, 'MAV_FWDEXTSP'):
            add(WARN, name, 'DDS 負責控制、同時跑 MAVROS：確認沒有載入會送目標點的 MAVROS 外掛'
                '（setpoint_*），或把 MAV_FWDEXTSP 設 0')

        # 6. 地面站一定走 MAVLink
        if uses.get('gcs') and not any(c for k, c in cfg.items() if k.startswith('MAV_')) and not v.get('sitl'):
            add(ERROR, name, '要接地面站，但沒有任何 MAV_x_CONFIG；QGC 只講 MAVLink')

        # 7. 參數、任務、日誌、MAVFTP 不在 dds_topics.yaml 裡
        for need in ('params', 'mission', 'logs', 'ftp'):
            if uses.get(need) == 'dds':
                add(ERROR, name, f'{need} 不能走 uXRCE-DDS（v1.17.0 的 dds_topics.yaml 沒有這些主題），要走 MAVLink')

        # 8. 多機：sysid、命名空間、session key
        sysid = _p(v, 'MAV_SYS_ID')
        if sysid in seen_sysid:
            add(ERROR, name, f'MAV_SYS_ID={sysid} 和 {seen_sysid[sysid]} 重複')
        seen_sysid[sysid] = name

        if uses.get('dds'):
            ns = namespace_for(v.get('sitl_instance', 0) if v.get('sitl') else 0,
                               _p(v, 'UXRCE_DDS_NS_IDX'), v.get('namespace'))
            key = (_p(v, 'UXRCE_DDS_DOM_ID'), ns)
            if key in seen_ns:
                add(ERROR, name, f"命名空間 '{ns or '(空)'}' 在 domain {key[0]} 裡和 {seen_ns[key]} 重複，"
                    '主題會混在一起')
            seen_ns[key] = name
            agent = v.get('agent', 0)
            skey = (agent, _p(v, 'UXRCE_DDS_KEY'))
            if skey in seen_key:
                add(ERROR, name, f'UXRCE_DDS_KEY={skey[1]} 和 {seen_key[skey]} 重複，'
                    '接同一個 Agent 的客戶端 key 要不同')
            seen_key[skey] = name
            add(INFO, name, f"ROS 2 主題前綴：/{ns + '/' if ns else ''}fmu/...")

    return out


def main(argv):
    if len(argv) >= 2 and argv[0] == 'ip':
        if argv[1] == '-r':
            print(param_to_ip(int(argv[2])))
        else:
            print(ip_to_param(argv[1]))
        return 0
    if len(argv) != 2 or argv[0] != 'check':
        print(__doc__)
        return 2
    with open(argv[1], encoding='utf-8') as f:
        plan = json.load(f)
    findings = check(plan)
    for level, where, msg in findings:
        print(f'{level:5} [{where}] {msg}')
    errors = sum(1 for f in findings if f[0] == ERROR)
    print(f'-- {errors} 個錯誤，{sum(1 for f in findings if f[0] == WARN)} 個警告')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
