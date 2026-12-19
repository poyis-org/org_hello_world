#!/usr/bin/env python3
"""深入篇：完全走 uXRCE-DDS 的 Offboard 範例，示範和 MAVLink 共存時要注意的三件事：
  1. 只認自己那道指令的 ACK（用 source_system/source_component 分辨）
  2. 有人在 QGC 或遙控器上把模式切走，就讓出控制，不搶回來
  3. 目標點用 ROS 慣用的 ENU 寫，送出前轉成 PX4 的 NED

先決條件同 hello_dds.py。用法：
  python3 offboard_dds.py            # 懸停 3 公尺 10 秒後降落
同資料夾要有 px4ros.py 和 offboard_logic.py。2026-12-19 在 PX4 v1.17.0 SITL（ROS 2 Humble）驗證。
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleCommandAck, VehicleStatus)

from offboard_logic import OffboardSequencer
from px4ros import enu_to_ned, ros_now_us, yaw_enu_to_ned

SOURCE_SYSTEM = 1          # 和飛控同一個系統
SOURCE_COMPONENT = 191     # MAV_COMP_ID_ONBOARD_COMPUTER；ACK 會回到這個編號


def versioned(base, msg_class):
    v = getattr(msg_class, 'MESSAGE_VERSION', 0)   # 沒有版本號的訊息類別沒有這個屬性
    return f'{base}_v{v}' if v else base


class OffboardDDS(Node):
    def __init__(self):
        super().__init__('offboard_dds')
        self.seq = OffboardSequencer(SOURCE_SYSTEM, SOURCE_COMPONENT, altitude=3.0, hover_s=10.0)
        self.target_system = 1     # 收到 VehicleStatus 後改用飛控回報的 system_id

        self.ocm_pub = self.create_publisher(
            OffboardControlMode, versioned('/fmu/in/offboard_control_mode', OffboardControlMode), 10)
        self.sp_pub = self.create_publisher(
            TrajectorySetpoint, versioned('/fmu/in/trajectory_setpoint', TrajectorySetpoint), 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, versioned('/fmu/in/vehicle_command', VehicleCommand), 10)

        self.create_subscription(VehicleStatus, versioned('/fmu/out/vehicle_status', VehicleStatus),
                                 self.on_status, qos_profile_sensor_data)
        self.create_subscription(VehicleCommandAck,
                                 versioned('/fmu/out/vehicle_command_ack', VehicleCommandAck),
                                 self.on_ack, qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.loop)

    # ---- 輸入 ----
    def on_status(self, msg):
        self.target_system = msg.system_id
        self.seq.on_status(msg.nav_state, msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def on_ack(self, msg):
        if self.seq.on_ack(msg.command, msg.result, msg.target_system, msg.target_component):
            self.get_logger().info(f'ACK 指令 {msg.command} 結果 {msg.result}')

    # ---- 主迴圈 ----
    def planner(self):
        """你的演算法放這裡。這裡用 ROS 習慣的 ENU 寫「原地上方 3 公尺、機頭朝北」。"""
        pos_enu = (0.0, 0.0, 3.0)
        yaw_enu = math.pi / 2       # ENU 的 90 度 = 朝北
        x, y, z = enu_to_ned(pos_enu)
        return (x, y, z, yaw_enu_to_ned(yaw_enu))

    def loop(self):
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns / 1e9
        self.seq.new_target(self.planner(), now)
        for act in self.seq.tick(now):
            if act[0] == 'setpoint':
                self.publish_setpoint(act[1], now_ns)
            elif act[0] == 'command':
                self.publish_command(act[1], act[2], now_ns)
            elif act[0] == 'log':
                self.get_logger().info(act[1])
        if self.seq.state in ('DONE', 'YIELDED', 'ABORTED'):
            self.get_logger().info(f'結束：{self.seq.state}')
            self.timer.cancel()

    def publish_setpoint(self, target, now_ns):
        ocm = OffboardControlMode()
        ocm.position = True              # 告訴 PX4：這次給的是位置
        ocm.timestamp = ros_now_us(now_ns)
        self.ocm_pub.publish(ocm)

        sp = TrajectorySetpoint()
        x, y, z, yaw = target
        sp.position = [x, y, z]
        nan = float('nan')
        sp.velocity = [nan, nan, nan]    # NaN = 這一項不控制
        sp.acceleration = [nan, nan, nan]
        sp.yaw = yaw
        sp.timestamp = ros_now_us(now_ns)
        self.sp_pub.publish(sp)

    def publish_command(self, command, params, now_ns):
        msg = VehicleCommand()
        msg.command = command
        p = list(params) + [0.0] * (7 - len(params))
        msg.param1, msg.param2, msg.param3, msg.param4 = p[0], p[1], p[2], p[3]
        msg.param5, msg.param6, msg.param7 = p[4], p[5], p[6]
        msg.target_system = self.target_system
        msg.target_component = 1
        msg.source_system = SOURCE_SYSTEM
        msg.source_component = SOURCE_COMPONENT
        msg.from_external = True
        msg.timestamp = ros_now_us(now_ns)
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = OffboardDDS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
