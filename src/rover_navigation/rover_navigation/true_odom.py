"""
true_odom - SIMULATION ONLY (sim_nav true_position:=true): the rover's position straight from
Gazebo (its TRUE pose, /ground_truth/odom), so it can never get lost. For WATCHING the mission
logic (dig loop) for many trips. The real rover has no such thing: there the position comes from
wheels + ZED gyro + camera (EKF) and RTAB-Map.

Why: in the plain simulated arena the camera odometry sometimes jumps metres (too few features),
and the simulated wheels skid on every spin -> after 1-2 trips Gazebo and RViz disagree.

What it publishes (camera odometry is switched off in this mode):
  TF odom -> wheel_odom   so that odom -> base_footprint = the true pose in the map frame
                          (wheel_odom -> base_footprint stays the wheels' own; map -> odom = 0)
  /odom                   the same pose (the start alignment reads it)
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """2-D poses (x, y, yaw): a then b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def pose_of(t):
    return (t.translation.x, t.translation.y, yaw_of(t.rotation))


class TrueOdom(Node):
    def __init__(self):
        super().__init__('true_odom')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.br = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.world_map, self.told = None, False

    def on_truth(self, m):
        try:
            if self.world_map is None:
                self.world_map = pose_of(self.tf.lookup_transform('world', 'map', Time()).transform)
            wheel = pose_of(self.tf.lookup_transform('wheel_odom', 'base_footprint',
                                                     Time()).transform)
        except Exception:                                  # noqa: BLE001 - TF not there yet
            return
        p = m.pose.pose
        truth = (p.position.x, p.position.y, yaw_of(p.orientation))   # world -> base_footprint
        base = compose(inverse(self.world_map), truth)                 # odom (= map) -> base
        corr = compose(base, inverse(wheel))                           # odom -> wheel_odom
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id, t.child_frame_id = 'odom', 'wheel_odom'
        t.transform.translation.x, t.transform.translation.y = corr[0], corr[1]
        t.transform.rotation.z = math.sin(corr[2] / 2)
        t.transform.rotation.w = math.cos(corr[2] / 2)
        self.br.sendTransform(t)
        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id, o.child_frame_id = 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = base[0], base[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(base[2] / 2), \
            math.cos(base[2] / 2)
        o.twist = m.twist
        self.odom.publish(o)
        if not self.told:
            self.told = True
            self.get_logger().info('DEMO: rover position = Gazebo\'s TRUE position (no camera '
                                   'odometry) - simulation only')


def main():
    rclpy.init()
    n = TrueOdom()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
