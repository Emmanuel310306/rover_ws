"""rover_watch.py - listens to OUR ROVER's real topics and prints a one-line status every second.
Works with the simulation (sim_nav / sim.launch) and the real rover (real_nav / manual_drive).

    python3 ~/rover_ws/tutorial/examples/rover_watch.py
    (simulation: add  --ros-args -p use_sim_time:=true)
"""
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


class RoverWatch(Node):
    def __init__(self):
        super().__init__('rover_watch')
        self.cmd = self.odom = self.act = None
        # the speed command that goes to the wheels (Nav2, teleop or the manual window send it)
        self.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
                                 lambda m: setattr(self, 'cmd', m), 10)
        # where the rover thinks it is (odometry)
        self.create_subscription(Odometry, '/diff_drive_controller/odom',
                                 lambda m: setattr(self, 'odom', m), 10)
        # linear actuator position 0.0 (in) .. 1.0 (out) - real rover only
        self.create_subscription(Float32, '/actuator/position',
                                 lambda m: setattr(self, 'act', m), 10)
        self.create_timer(1.0, self.show)

    def show(self):
        parts = []
        if self.cmd:
            t = self.cmd.twist
            parts.append(f'command v={t.linear.x:+.2f} m/s w={t.angular.z:+.2f} rad/s')
        if self.odom:
            p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            parts.append(f'odom x={p.x:+.2f} y={p.y:+.2f} m heading={yaw:+.0f} deg')
        if self.act:
            parts.append(f'actuator {100 * self.act.data:.0f} %')
        self.get_logger().info(' | '.join(parts) or 'waiting for rover topics ...')


def main():
    rclpy.init()
    node = RoverWatch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise               # a real error in our code -> show it
        # else: Ctrl+C arrived while a message was being read - normal, nothing to show
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
