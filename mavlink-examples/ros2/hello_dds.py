#!/usr/bin/env python3
"""入門篇：從 ROS 2 這條路（uXRCE-DDS）讀 PX4 的模式、解鎖狀態和位置。

先決條件：ROS 2 Humble 或 Jazzy、已編好 px4_msgs（release/1.17 分支）的工作區、
MicroXRCEAgent udp4 -p 8888 在跑、PX4 SITL 已啟動。
用法：
  source ~/ws_px4/install/setup.bash
  python3 hello_dds.py
同資料夾要有 px4ros.py（只用到模式名稱對照）。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

from px4ros import mode_from_nav_state


def versioned(base, msg_class):
    """PX4 v1.16 起，版本不是 0 的訊息主題名稱會加 _v<版本>，例如 vehicle_status_v1。"""
    v = getattr(msg_class, 'MESSAGE_VERSION', 0)   # 沒有版本號的訊息類別沒有這個屬性
    return f'{base}_v{v}' if v else base


class Hello(Node):
    def __init__(self):
        super().__init__('hello_dds')
        # PX4 送出的主題是 best effort，ROS 2 預設的 reliable 訂閱收不到，所以用 sensor data QoS
        self.create_subscription(VehicleStatus, versioned('/fmu/out/vehicle_status', VehicleStatus),
                                 self.on_status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition,
                                 versioned('/fmu/out/vehicle_local_position', VehicleLocalPosition),
                                 self.on_position, qos_profile_sensor_data)
        self.last = None
        self.pos = None
        self.create_timer(1.0, self.print_position)

    def on_status(self, msg):
        armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        now = (msg.nav_state, armed)
        if now != self.last:                       # 狀態有變才印
            self.last = now
            self.get_logger().info(f'[DDS] 模式={mode_from_nav_state(msg.nav_state)} '
                                   f'{"已解鎖" if armed else "未解鎖"}')

    def on_position(self, msg):
        self.pos = msg

    def print_position(self):
        p = self.pos
        if p is not None and p.xy_valid and p.z_valid:
            # PX4 用 NED：z 是往下為正，所以高度要加負號
            self.get_logger().info(f'[DDS] 北 {p.x:6.2f} m  東 {p.y:6.2f} m  高 {-p.z:5.2f} m')


def main():
    rclpy.init()
    node = Hello()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
