import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

class Takeoff(Node):
    def __init__(self):
        super().__init__('takeoff')
        self.connected = False
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')

    def on_state(self, msg):
        self.connected = msg.connected

    def call(self, client, request):
        client.wait_for_service()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

def main():
    rclpy.init()
    node = Takeoff()

    # 1. 連線：等 MAVROS 回報已經接上飛控
    while not node.connected:
        rclpy.spin_once(node)

    # 2. 切到 Takeoff 模式，再解鎖
    node.call(node.mode_client, SetMode.Request(custom_mode='AUTO.TAKEOFF'))
    result = node.call(node.arm_client, CommandBool.Request(value=True))
    node.get_logger().info(f'解鎖成功：{result.success}')
    rclpy.shutdown()

main()
