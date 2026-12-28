"""talker.py - the smallest PUBLISHER: sends a text message on the topic /chatter twice a second.

    source ~/rover_ws/rover_env.sh
    python3 ~/rover_ws/tutorial/examples/talker.py
"""
import rclpy                                  # the ROS 2 Python library
from rclpy.node import Node                   # every ROS program is built from Nodes
from std_msgs.msg import String               # the message TYPE: a box with one text field "data"


class Talker(Node):
    def __init__(self):
        super().__init__('talker')                                 # node name (ros2 node list)
        self.pub = self.create_publisher(String, 'chatter', 10)    # type, topic, queue size
        self.count = 0
        self.create_timer(0.5, self.tick)                          # call tick() every 0.5 s

    def tick(self):
        msg = String()
        msg.data = f'hello rover team #{self.count}'
        self.pub.publish(msg)                                      # send it to every subscriber
        self.get_logger().info(f'sent: "{msg.data}"')
        self.count += 1


def main():
    rclpy.init()                # start ROS in this program
    node = Talker()
    try:
        rclpy.spin(node)        # wait for timers / messages and run their callbacks, forever
    except KeyboardInterrupt:   # Ctrl+C
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
