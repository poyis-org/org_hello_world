import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State

class LinkWatcher(Node):
    def __init__(self):
        super().__init__("link_watcher")
        self.connected = None
        self.create_subscription(State, "/mavros/state", self.on_state, qos_profile_sensor_data)

    def on_state(self, msg):
        if msg.connected != self.connected:
            self.connected = msg.connected
            self.get_logger().info(f"connected={msg.connected} mode={msg.mode} armed={msg.armed}")

rclpy.init()
rclpy.spin(LinkWatcher())
