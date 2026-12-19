"""px4ros、link_plan、offboard_logic 的單元測試：python3 -m pytest -q test_ros2_tools.py"""
import copy
import json
import math
import os

import pytest

from px4ros import (agent_to_px4_us, dds_topic, enu_to_ned, flu_to_frd, heartbeat_custom_mode,
                    ip_to_param, mode_from_custom, mode_from_nav_state, namespace_for, param_to_ip,
                    px4_to_agent_us, q_enu_flu_to_ned_frd, q_from_yaw, q_rotate, ros_now_us,
                    ros_topic, set_mode_params, split_versioned, topic_for, yaw_enu_to_ned)
import link_plan
from offboard_logic import (ACK_ACCEPTED, CMD_ARM_DISARM, CMD_DO_SET_MODE, CMD_NAV_LAND,
                            OFFBOARD_NAV, OffboardSequencer)

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------- 主題名稱 ----------

def test_topic_names():
    assert ros_topic('/fmu/out/vehicle_status', 1) == '/fmu/out/vehicle_status_v1'
    assert ros_topic('/fmu/in/trajectory_setpoint', 0) == '/fmu/in/trajectory_setpoint'
    assert ros_topic('fmu/out/vehicle_status', 1, 'px4_1') == '/px4_1/fmu/out/vehicle_status_v1'
    assert dds_topic('/fmu/out/vehicle_status', 1, 'uav_3') == 'rt/uav_3/fmu/out/vehicle_status_v1'
    assert topic_for('/fmu/out/vehicle_local_position', 'VehicleLocalPosition') == \
        '/fmu/out/vehicle_local_position_v1'
    assert topic_for('/fmu/out/vehicle_odometry', 'VehicleOdometry') == '/fmu/out/vehicle_odometry'


def test_split_versioned():
    assert split_versioned('/fmu/out/vehicle_status_v1') == ('/fmu/out/vehicle_status', 1)
    assert split_versioned('/fmu/in/trajectory_setpoint') == ('/fmu/in/trajectory_setpoint', 0)
    assert split_versioned('/fmu/out/estimator_status_flags') == ('/fmu/out/estimator_status_flags', 0)


def test_namespace_priority():
    assert namespace_for() == ''
    assert namespace_for(instance=2) == 'px4_2'
    assert namespace_for(ns_idx=7) == 'uav_7'
    assert namespace_for(ns_idx=10000) == ''
    assert namespace_for(instance=2, ns_idx=7, explicit='drone') == 'drone'
    assert namespace_for(instance=1, explicit='') == ''     # PX4_UXRCE_DDS_NS= 清空


# ---------- IP ----------

@pytest.mark.parametrize('ip,val', [('127.0.0.1', 2130706433), ('192.168.1.2', -1062731518),
                                    ('10.41.10.1', 170461697), ('0.0.0.0', 0),
                                    ('255.255.255.255', -1)])
def test_ip_roundtrip(ip, val):
    assert ip_to_param(ip) == val
    assert param_to_ip(val) == ip


def test_ip_rejects_bad():
    with pytest.raises(ValueError):
        ip_to_param('192.168.1')
    with pytest.raises(ValueError):
        ip_to_param('192.168.1.300')


# ---------- 座標系 ----------

def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_vectors():
    assert enu_to_ned((1.0, 2.0, 3.0)) == (2.0, 1.0, -3.0)
    assert enu_to_ned(enu_to_ned((1.0, 2.0, 3.0))) == (1.0, 2.0, 3.0)
    assert flu_to_frd((1.0, 2.0, 3.0)) == (1.0, -2.0, -3.0)


@pytest.mark.parametrize('yaw_enu,yaw_ned', [(0.0, math.pi / 2), (math.pi / 2, 0.0),
                                             (math.pi, -math.pi / 2), (-math.pi / 2, math.pi)])
def test_yaw(yaw_enu, yaw_ned):
    got = yaw_enu_to_ned(yaw_enu)
    assert abs(math.atan2(math.sin(got - yaw_ned), math.cos(got - yaw_ned))) < 1e-9


def test_quaternion_matches_vector_rules():
    # 任意姿態：轉換後的四元數作用在 FRD 向量上，要等於「先轉 FLU、用原姿態轉、再轉 NED」
    q = (0.8, 0.1, -0.3, 0.5)
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    q2 = q_enu_flu_to_ned_frd(q)
    for v_frd in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.3, -0.2, 0.9)]:
        expect = enu_to_ned(q_rotate(q, flu_to_frd(v_frd)))
        assert close(q_rotate(q2, v_frd), expect)


def test_level_heading_east():
    # ROS：機頭朝東、水平 = 單位四元數；PX4：偏航 +90 度
    q = q_enu_flu_to_ned_frd((1.0, 0.0, 0.0, 0.0))
    assert close(q, q_from_yaw(math.pi / 2))
    assert close(q_enu_flu_to_ned_frd(q), (1.0, 0.0, 0.0, 0.0))


# ---------- 時間戳 ----------

def test_timestamps():
    offset = 1_700_000_000_000_000 - 50_000_000       # Agent 時間 - PX4 開機時間
    assert px4_to_agent_us(50_000_000, offset) == 1_700_000_000_000_000
    assert agent_to_px4_us(0, offset, 60_000_000) == 60_000_000
    assert agent_to_px4_us(1_700_000_000_000_000, offset, 60_000_000) == 50_000_000
    # 比 PX4 現在還晚的時間（時鐘飄移）會被夾到現在
    assert agent_to_px4_us(1_700_000_020_000_000, offset, 60_000_000) == 60_000_000
    assert ros_now_us(1_234_567_891) == 1_234_567


# ---------- 模式 ----------

def test_modes():
    assert set_mode_params('OFFBOARD') == (1.0, 6.0, 0.0)
    assert set_mode_params('HOLD') == (1.0, 4.0, 3.0)
    assert heartbeat_custom_mode('OFFBOARD') == 0x00060000
    assert heartbeat_custom_mode('HOLD') == 0x03040000
    assert mode_from_custom(0x03040000) == 'HOLD'
    assert mode_from_custom(0x00060000) == 'OFFBOARD'
    assert mode_from_custom(heartbeat_custom_mode('EXTERNAL1')) == 'EXTERNAL1'
    assert mode_from_nav_state(14) == 'OFFBOARD'
    assert mode_from_nav_state(23) == 'EXTERNAL1'


# ---------- link_plan ----------

def load_example():
    with open(os.path.join(HERE, 'plan_example.json'), encoding='utf-8') as f:
        return json.load(f)


def levels(findings, level):
    return [m for lv, _, m in findings if lv == level]


def test_example_plan_ok():
    assert levels(link_plan.check(load_example()), 'ERROR') == []


def test_port_conflict():
    p = load_example()
    p['vehicles'][0]['params']['MAV_1_CONFIG'] = 'TELEM2'
    errs = levels(link_plan.check(p), 'ERROR')
    assert any('TELEM2 同時被' in e for e in errs)


def test_both_paths_send_setpoints():
    p = load_example()
    p['vehicles'][0]['uses']['mavlink_setpoints'] = True
    assert any('後寫的蓋掉先寫的' in e for e in levels(link_plan.check(p), 'ERROR'))
    p['vehicles'][0]['params']['MAV_FWDEXTSP'] = 0
    f = link_plan.check(p)
    assert levels(f, 'ERROR') == [] and any('MAV_FWDEXTSP=0' in w for w in levels(f, 'WARN'))


def test_domain_and_params_over_dds():
    p = load_example()
    p['companion']['ros_domain_id'] = 5
    p['vehicles'][0]['uses']['params'] = 'dds'
    errs = levels(link_plan.check(p), 'ERROR')
    assert any('ROS_DOMAIN_ID=5' in e for e in errs)
    assert any('params 不能走' in e for e in errs)


def test_ethernet_ip_and_port():
    p = load_example()
    v = p['vehicles'][0]['params']
    v['UXRCE_DDS_CFG'] = 'Ethernet'
    p['companion']['agents'] = [{'transport': 'udp', 'port': 8888}]
    errs = levels(link_plan.check(p), 'ERROR')
    assert any('解出來是 127.0.0.1' in e and '-1062731518' in e for e in errs)
    v['UXRCE_DDS_AG_IP'] = -1062731518
    v['UXRCE_DDS_PRT'] = 9999
    errs = levels(link_plan.check(p), 'ERROR')
    assert errs == ['UXRCE_DDS_PRT=9999，但沒有 Agent 在這個 UDP 埠上聽']


def test_agent_port_clash_on_companion():
    p = load_example()
    p['companion']['agents'] = [{'transport': 'udp', 'port': 14540}]
    assert any('14540 已被其他程式占用' in e for e in levels(link_plan.check(p), 'ERROR'))


def test_low_baud_warning():
    p = load_example()
    p['vehicles'][0]['params']['SER_TEL2_BAUD'] = 57600
    assert any('鮑率 57600' in w for w in levels(link_plan.check(p), 'WARN'))


def test_multi_vehicle():
    p = load_example()
    v2 = copy.deepcopy(p['vehicles'][0])
    v2['name'] = 'x500b'
    p['vehicles'].append(v2)
    errs = levels(link_plan.check(p), 'ERROR')
    assert any('MAV_SYS_ID=1' in e for e in errs)
    assert any('命名空間' in e for e in errs)
    assert any('UXRCE_DDS_KEY=1' in e for e in errs)
    v2['params'].update({'MAV_SYS_ID': 2, 'UXRCE_DDS_KEY': 2, 'UXRCE_DDS_NS_IDX': 1})
    assert levels(link_plan.check(p), 'ERROR') == []


def test_hardware_dds_needs_cfg():
    p = load_example()
    del p['vehicles'][0]['params']['UXRCE_DDS_CFG']
    assert any('UXRCE_DDS_CFG 沒設' in e for e in levels(link_plan.check(p), 'ERROR'))


# ---------- offboard_logic ----------

class FakePX4:
    """極簡的 PX4：收到 DO_SET_MODE(1,6) 就切 Offboard，收到解鎖就解鎖，LAND 後幾秒上鎖。"""

    def __init__(self, seq):
        self.seq, self.nav, self.armed, self.land_at = seq, 2, False, None
        self.commands = []

    def handle(self, acts, now):
        for a in acts:
            if a[0] != 'command':
                continue
            cmd, params = a[1], a[2]
            self.commands.append(cmd)
            if cmd == CMD_DO_SET_MODE and params[:2] == (1.0, 6.0):
                self.nav = OFFBOARD_NAV
            elif cmd == CMD_ARM_DISARM:
                self.armed = True
            elif cmd == CMD_NAV_LAND:
                self.nav, self.land_at = 18, now
            self.seq.on_ack(cmd, ACK_ACCEPTED, 1, 191)
        if self.land_at is not None and now - self.land_at > 3:
            self.armed = False
        self.seq.on_status(self.nav, self.armed)


def run(seq, px4, until, planner=lambda t: True):
    states, setpoints = [], 0
    t = 0.0
    while t < until:
        if planner(t):
            seq.new_target(seq.target, t)
        acts = seq.tick(t)
        setpoints += sum(1 for a in acts if a[0] == 'setpoint')
        px4.handle(acts, t)
        states.append(seq.state)
        t = round(t + 0.1, 1)
    return states, setpoints


def test_full_flight():
    seq = OffboardSequencer(hover_s=2.0)
    px4 = FakePX4(seq)
    states, n = run(seq, px4, 10.0)
    assert states[-1] == 'DONE'
    assert px4.commands == [CMD_DO_SET_MODE, CMD_ARM_DISARM, CMD_NAV_LAND]
    assert seq.target == (0.0, 0.0, -3.0, 0.0)
    # 切模式前至少送了 1 秒（10 圈）目標點
    first_switch = states.index('SWITCH')
    assert first_switch >= 12


def test_ignores_other_peoples_ack():
    seq = OffboardSequencer()
    seq.ack.send(CMD_DO_SET_MODE, (1.0, 6.0, 0.0), 0.0)
    assert seq.on_ack(CMD_DO_SET_MODE, ACK_ACCEPTED, 255, 190) is False   # QGC 的
    assert seq.ack.result is None
    assert seq.on_ack(CMD_DO_SET_MODE, ACK_ACCEPTED, 1, 191) is True
    assert seq.ack.result == ACK_ACCEPTED


def test_retry_then_give_up():
    seq = OffboardSequencer()
    acts = seq.ack.send(CMD_DO_SET_MODE, (1.0, 6.0, 0.0), 0.0)
    assert acts[0] == 'command'
    assert seq.ack.poll(0.3) is None
    assert seq.ack.poll(0.6)[0] == 'command'
    assert seq.ack.poll(1.2)[0] == 'command'
    assert seq.ack.poll(1.8) == ('give_up', CMD_DO_SET_MODE)


def test_watchdog_switches_to_hold():
    seq = OffboardSequencer(hover_s=100.0)
    px4 = FakePX4(seq)
    states, _ = run(seq, px4, 8.0, planner=lambda t: t < 5.0)
    assert states[-1] == 'ABORTED'
    assert px4.commands[-1] == CMD_DO_SET_MODE        # 最後一道是切 Hold


def test_yields_when_mode_taken_away():
    seq = OffboardSequencer(hover_s=100.0)
    px4 = FakePX4(seq)
    run(seq, px4, 4.0)
    assert seq.state == 'HOVER'
    px4.nav = 2                                         # 飛手在 QGC 切回 Position
    seq.on_status(px4.nav, px4.armed)
    acts = seq.tick(4.1)
    assert seq.state == 'YIELDED'
    assert not any(a[0] == 'setpoint' for a in acts)
    assert seq.tick(4.2) == []
