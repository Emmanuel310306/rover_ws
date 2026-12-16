"""
odom_check: shows how far the rover THINKS it drove / turned (from the encoders), so you can
compare it with what the real rover did and calibrate config/rover_base.yaml.

    ros2 run rover_hardware odom_check

Counts from the moment it starts. Press Ctrl+C and start it again to reset to 0.
  distance = straight-line distance from the start point (metres)
  turned   = total turning angle in degrees (+ = left, - = right), counts past 360
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class OdomCheck(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.start = None
        self.last_yaw = None
        self.turned = 0.0
        self.dist = 0.0
        self.create_subscription(Odometry, 'diff_drive_controller/odom', self.on_odom, 10)
        self.create_timer(0.5, self.show)
        print('odom_check: drive the rover, then compare these numbers with the real rover.')

    def on_odom(self, msg):
        p = msg.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        if self.start is None:
            self.start, self.last_yaw = (p.position.x, p.position.y), yaw
            return
        d = yaw - self.last_yaw
        d = math.atan2(math.sin(d), math.cos(d))
        self.turned += d
        self.last_yaw = yaw
        self.dist = math.hypot(p.position.x - self.start[0], p.position.y - self.start[1])

    def show(self):
        if self.start is None:
            print('  waiting for /diff_drive_controller/odom ... (is the twin launch running?)')
            return
        print(f'  distance {self.dist:6.3f} m     turned {math.degrees(self.turned):+7.1f} deg',
              flush=True)


def main():
    rclpy.init()
    node = OdomCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
