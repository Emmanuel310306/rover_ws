"""
vo_watchdog: gets the camera's visual odometry going again after it loses track.

Visual odometry can lose track (camera blocked, blank view, frames dropped while the laptop is
busy). While lost, the rover keeps moving on WHEEL odometry (TF odom -> wheel_odom stays fixed,
wheel_odom -> base_footprint keeps moving), so Nav2 does not stop.
But visual odometry keeps trying to match the view at the place where it got lost, and the rover
is no longer there, so it may never recover.

This node: if visual odometry has been lost for longer than `lost_timeout`, it restarts it at
the rover's CURRENT position (last camera position + wheel motion since), using
/rgbd_odometry/reset_odom_to_pose. RTAB-Map then removes the small wheel-odometry error when it
recognises a place it has seen before.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rtabmap_msgs.msg import OdomInfo
from rtabmap_msgs.srv import ResetPose
from tf2_ros import Buffer, TransformListener


class VoWatchdog(Node):
    def __init__(self):
        super().__init__('vo_watchdog')
        self.declare_parameter('lost_timeout', 1.0)    # s lost before restarting
        self.declare_parameter('min_interval', 3.0)    # s between two restarts
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        g = lambda n: self.get_parameter(n).value
        self.lost_timeout, self.min_interval = g('lost_timeout'), g('min_interval')
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cli = self.create_client(ResetPose, '/rgbd_odometry/reset_odom_to_pose')
        self.lost_since = None
        self.last_reset = -1e9
        self.resets = 0
        self.create_subscription(OdomInfo, '/odom_info', self.on_info, 10)
        self.get_logger().info('VO watchdog ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, msg):
        t = self.now()
        if not msg.lost:
            if self.lost_since is not None:
                self.get_logger().info(f'visual odometry tracking again '
                                       f'(was lost {t - self.lost_since:.1f} s)')
            self.lost_since = None
            return
        if self.lost_since is None:
            self.lost_since = t
            self.get_logger().warn('visual odometry LOST - rover continues on wheel odometry')
            return
        if t - self.lost_since < self.lost_timeout or t - self.last_reset < self.min_interval:
            return
        try:
            tr = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time()).transform
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'cannot restart VO yet: {e}', throttle_duration_sec=5.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn('reset_odom_to_pose service not available',
                                   throttle_duration_sec=5.0)
            return
        q = tr.rotation
        req = ResetPose.Request()
        req.x, req.y, req.z = tr.translation.x, tr.translation.y, 0.0
        req.roll = req.pitch = 0.0
        req.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.cli.call_async(req)
        self.last_reset = t
        self.resets += 1
        self.get_logger().warn(f'restarting visual odometry at x={req.x:.2f} y={req.y:.2f} '
                               f'yaw={math.degrees(req.yaw):.0f} deg (restart #{self.resets})')


def main():
    rclpy.init()
    node = VoWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
