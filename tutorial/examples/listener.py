"""listener.py - the smallest SUBSCRIBER: prints every message that arrives on /chatter.

    source ~/rover_ws/rover_env.sh
    python3 ~/rover_ws/tutorial/examples/listener.py
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Listener(Node):
    def __init__(self):
        super().__init__('listener')
        # same TYPE + same TOPIC name as the talker -> ROS connects them automatically
        self.create_subscription(String, 'chatter', self.on_message, 10)

    def on_message(self, msg):                 # a "callback": ROS calls it for each message
        self.get_logger().info(f'heard: "{msg.data}"')


def main():
    rclpy.init()
    node = Listener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
