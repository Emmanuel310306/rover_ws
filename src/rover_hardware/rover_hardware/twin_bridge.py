"""
twin_bridge: makes the Gazebo rover copy the REAL rover (digital twin).

Reads the real wheel speeds measured by the real encoders
    /encoders/left/rpm, /encoders/right/rpm      (std_msgs/Float64, from encoder_monitor)
and sends the same speeds to the 4 Gazebo wheels
    /wheel_velocity_controller/commands         (std_msgs/Float64MultiArray, rad/s)
Order: [left_front, left_back, right_front, right_back]  (one encoder per side, like the real robot)

So: turn a real wheel by hand, or drive the real rover -> the Gazebo wheels turn the same way.

The Gazebo rover BODY follows the real rover's odometry (the same motion RViz shows):
    /diff_drive_controller/odom (from rover_base)  ->  /twin/cmd_vel  ->  Gazebo VelocityControl
A 4-wheel skid-steer rover slips sideways when it turns, so wheel speeds alone would make Gazebo
turn less than RViz. Distance and turning are calibrated in ONE place:
    rover_hardware/config/rover_base.yaml : wheel_radius, wheel_separation
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Float64, Float64MultiArray


class TwinBridge(Node):
    def __init__(self):
        super().__init__('twin_bridge')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('timeout', 0.5)   # s without encoder data -> Gazebo wheels stop
        self.timeout = self.get_parameter('timeout').value
        self.rpm = {'left': 0.0, 'right': 0.0}
        self.stamp = {'left': 0.0, 'right': 0.0}
        for side in ('left', 'right'):
            self.create_subscription(Float64, f'encoders/{side}/rpm',
                                     lambda m, s=side: self.on_rpm(s, m), 10)
        self.pub = self.create_publisher(Float64MultiArray, 'wheel_velocity_controller/commands', 10)
        # Gazebo body: feed-forward = real odometry speed, plus a correction that pulls the
        # Gazebo rover onto the pose RViz shows (removes drift, e.g. Gazebo slower than real time)
        self.declare_parameter('start_x', 1.0)      # where the rover was spawned (= world->odom)
        self.declare_parameter('start_y', 4.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('correction_gain', 2.0)   # 1/s
        g = lambda n: float(self.get_parameter(n).value)
        self.start = (g('start_x'), g('start_y'), g('start_yaw'))
        self.k = g('correction_gain')
        self.body_pub = self.create_publisher(Twist, 'twin/cmd_vel', 10)
        self.body = (0.0, 0.0)
        self.body_stamp = 0.0
        self.target = None          # (x, y, yaw) in the Gazebo world, from real odometry
        self.gz_pose = None         # (x, y, yaw) of the Gazebo rover
        self.gz_stamp = 0.0
        self.create_subscription(Odometry, 'diff_drive_controller/odom', self.on_odom, 10)
        self.create_subscription(TFMessage, 'twin/gazebo_pose', self.on_gz_pose, 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.last_log = 0.0
        self.get_logger().info('Digital twin: Gazebo wheels follow the real encoders')

    def on_rpm(self, side, msg):
        self.rpm[side] = msg.data
        self.stamp[side] = time.monotonic()

    def on_odom(self, msg):
        self.body = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.body_stamp = time.monotonic()
        p = msg.pose.pose
        ox, oy = p.position.x, p.position.y
        oyaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        sx, sy, syaw = self.start
        self.target = (sx + math.cos(syaw) * ox - math.sin(syaw) * oy,
                       sy + math.sin(syaw) * ox + math.cos(syaw) * oy,
                       syaw + oyaw)

    def on_gz_pose(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in ('rover', '') or len(msg.transforms) == 1:
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.gz_pose = (t.transform.translation.x, t.transform.translation.y, yaw)
                self.gz_stamp = time.monotonic()
                return

    def body_command(self, now):
        v, w = self.body if now - self.body_stamp < self.timeout else (0.0, 0.0)
        vy = 0.0
        if self.target is not None and self.gz_pose is not None and now - self.gz_stamp < 1.0:
            gx, gy, gyaw = self.gz_pose
            tx, ty, tyaw = self.target
            dx, dy = tx - gx, ty - gy
            ex = math.cos(gyaw) * dx + math.sin(gyaw) * dy       # error ahead of Gazebo rover
            ey = -math.sin(gyaw) * dx + math.cos(gyaw) * dy      # error to its left
            eyaw = math.atan2(math.sin(tyaw - gyaw), math.cos(tyaw - gyaw))
            clamp = lambda a, m: max(-m, min(m, a))
            v += clamp(self.k * ex, 0.5)
            vy = clamp(self.k * ey, 0.5)
            w += clamp(self.k * eyaw, 1.5)
        return v, vy, w

    def tick(self):
        now = time.monotonic()
        v, vy, wz = self.body_command(now)
        body = Twist()
        body.linear.x, body.linear.y, body.angular.z = float(v), float(vy), float(wz)
        self.body_pub.publish(body)
        w = {}
        for side in ('left', 'right'):
            rpm = self.rpm[side] if now - self.stamp[side] < self.timeout else 0.0
            w[side] = rpm * 2.0 * math.pi / 60.0      # rpm -> rad/s
        self.pub.publish(Float64MultiArray(data=[w['left'], w['left'], w['right'], w['right']]))
        if now - self.last_log > 2.0 and (abs(w['left']) > 0.05 or abs(w['right']) > 0.05):
            self.last_log = now
            self.get_logger().info(f'real wheels: L {self.rpm["left"]:+.1f} rpm, '
                                   f'R {self.rpm["right"]:+.1f} rpm -> Gazebo')


def main():
    rclpy.init()
    node = TwinBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
