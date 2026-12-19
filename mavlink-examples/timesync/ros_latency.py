#!/usr/bin/env python3
"""在 ROS 2 這端檢查時間戳是不是已經換成機上電腦的時鐘。

  python3 ros_latency.py dds       # 走 uXRCE-DDS：看 /fmu/out/timesync_status 和 /fmu/out/vehicle_odometry
  python3 ros_latency.py mavros    # 走 MAVROS：看 /mavros/imu/data 的 header.stamp

印出「現在 - 訊息時間戳」。時間戳已經換算好的話，這個數字是幾毫秒的正數（傳輸加處理延遲）；
沒換算（例如 UXRCE_DDS_SYNCT=0）會是幾十年那麼大，因為一邊是 UTC、一邊是飛控開機時間。
dds 模式另外用 estimated_offset 反推 PX4 開機多久了，確認正負號：estimated_offset = PX4 - Agent。
跑 --seconds 秒後印總結再結束（預設 20）。
"""
import argparse
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Latency(Node):
    def __init__(self, mode):
        super().__init__('ros_latency')
        self.mode = mode
        self.lat_ms = []
        self.lat_sample_ms = []
        self.raw = []                # 差了一年以上的訊息：timestamp 根本沒換算（還是 PX4 開機時間）
        self.ts = None
        if mode == 'dds':
            from px4_msgs.msg import TimesyncStatus, VehicleOdometry
            self.create_subscription(TimesyncStatus, '/fmu/out/timesync_status', self.on_ts, qos_profile_sensor_data)
            self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_px4, qos_profile_sensor_data)
        else:
            from sensor_msgs.msg import Imu
            self.create_subscription(Imu, '/mavros/imu/data', self.on_header, qos_profile_sensor_data)
        self.create_timer(2.0, self.report)

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def on_ts(self, msg):
        self.ts = msg

    def on_px4(self, msg):
        now = self.now_us()
        if now - msg.timestamp > 365 * 86400 * 1_000_000 and self.ts is not None:
            self.raw.append((now, msg.timestamp))
        self.lat_ms.append((now - msg.timestamp) / 1000)
        self.lat_sample_ms.append((now - msg.timestamp_sample) / 1000)

    def on_header(self, msg):
        stamp_us = msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1000
        self.lat_ms.append((self.now_us() - stamp_us) / 1000)

    def report(self):
        if self.lat_ms:
            last = self.lat_ms[-50:]
            self.get_logger().info(f'現在 - timestamp：中位數 {statistics.median(last):.2f} ms（最近 {len(last)} 則）')
        if self.ts is not None:
            px4_boot_s = (self.now_us() + self.ts.estimated_offset) / 1e6
            self.get_logger().info(
                f'timesync_status：source={self.ts.source_protocol} estimated_offset={self.ts.estimated_offset} us '
                f'RTT={self.ts.round_trip_time} us -> 推算 PX4 已開機 {px4_boot_s:.1f} s')

    def summary(self):
        if not self.lat_ms:
            print('沒收到資料')
            return
        q = statistics.quantiles(self.lat_ms, n=20)
        print(f'總結：{len(self.lat_ms)} 則，現在 - timestamp 最小 {min(self.lat_ms):.2f} ms、'
              f'中位數 {statistics.median(self.lat_ms):.2f} ms、95% {q[-1]:.2f} ms、最大 {max(self.lat_ms):.2f} ms')
        if self.lat_sample_ms:
            print(f'現在 - timestamp_sample 中位數 {statistics.median(self.lat_sample_ms):.2f} ms')
        if self.raw and len(self.raw) < len(self.lat_ms) / 2:
            print(f'有 {len(self.raw)} 則的 timestamp 沒換算（還是 PX4 開機時間），例如 PX4 時間 '
                  f'{[round(t / 1e6, 2) for _, t in self.raw[:5]]} s')
        if self.ts is not None:
            print(f'最後的 timesync_status：source={self.ts.source_protocol} '
                  f'estimated_offset={self.ts.estimated_offset} us，推算 PX4 已開機 '
                  f'{(self.now_us() + self.ts.estimated_offset) / 1e6:.1f} s')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['dds', 'mavros'])
    ap.add_argument('--seconds', type=float, default=20)
    a = ap.parse_args()
    rclpy.init()
    node = Latency(a.mode)
    end = node.get_clock().now().nanoseconds + int(a.seconds * 1e9)
    try:
        while rclpy.ok() and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.summary()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
