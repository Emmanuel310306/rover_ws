"""
encoder_sim: emulates the SCX3530 two-channel hall encoders in simulation.

Reads the simulated wheel angle (/joint_states from Gazebo via ros2_control) of the two
FRONT wheels and converts it into integer quadrature counts exactly like the
microcontroller on the real robot will do.

Publishes (the same interface the real hardware bridge will provide later):
    /encoders/left/ticks   std_msgs/Int64   cumulative signed count (+ = forward)
    /encoders/right/ticks  std_msgs/Int64
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64


class EncoderSim(Node):
    def __init__(self):
        super().__init__('encoder_sim')
        self.declare_parameter('counts_per_motor_rev', 48.0)
        self.declare_parameter('gear_ratio', 52.1)
        self.declare_parameter('left_joint', 'left_front_wheel_joint')
        self.declare_parameter('right_joint', 'right_front_wheel_joint')
        self.declare_parameter('publish_rate', 50.0)

        cpr_motor = self.get_parameter('counts_per_motor_rev').value
        gear = self.get_parameter('gear_ratio').value
        self.counts_per_wheel_rev = cpr_motor * gear
        self.left_joint = self.get_parameter('left_joint').value
        self.right_joint = self.get_parameter('right_joint').value

        self.left_angle = None
        self.right_angle = None
        self.left_offset = None   # encoders start at 0 like a freshly-reset counter
        self.right_offset = None

        self.pub_l = self.create_publisher(Int64, 'encoders/left/ticks', 10)
        self.pub_r = self.create_publisher(Int64, 'encoders/right/ticks', 10)
        self.create_subscription(JointState, 'joint_states', self.on_js, 10)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.publish)

        self.get_logger().info(
            f'Encoder sim: {cpr_motor:g} counts/motor rev x {gear:g} gear = '
            f'{self.counts_per_wheel_rev:.1f} counts per wheel revolution')

    def on_js(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name == self.left_joint:
                self.left_angle = pos
            elif name == self.right_joint:
                self.right_angle = pos

    def to_ticks(self, angle):
        return int(math.floor(angle / (2.0 * math.pi) * self.counts_per_wheel_rev))

    def publish(self):
        if self.left_angle is None or self.right_angle is None:
            return
        if self.left_offset is None:
            self.left_offset = self.left_angle
            self.right_offset = self.right_angle
        self.pub_l.publish(Int64(data=self.to_ticks(self.left_angle - self.left_offset)))
        self.pub_r.publish(Int64(data=self.to_ticks(self.right_angle - self.right_offset)))


def main():
    rclpy.init()
    node = EncoderSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
