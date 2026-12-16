"""
encoder_check: automatic encoder test.

Drives the rover straight for a set distance (measured by the ENCODERS, like the real robot
would), stops, then compares the encoder result with what really happened:
  * Gazebo ground truth (/ground_truth/odom, simulation only)
  * diff_drive_controller odometry (/diff_drive_controller/odom)
and checks the measured wheel rpm against the commanded speed.

    ros2 run rover_encoders encoder_check
    ros2 run rover_encoders encoder_check --ros-args -p distance:=1.0 -p speed:=0.2
    ros2 run rover_encoders encoder_check --ros-args -p distance:=-0.5   # reverse

Keep the rover away from rocks/walls: from the start-zone centre (1.0, 4.0) facing +x
there is ~1.6 m free ahead.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Int64


class EncoderCheck(Node):
    def __init__(self):
        super().__init__('encoder_check')
        self.declare_parameter('distance', 1.0)    # m, negative = reverse
        self.declare_parameter('speed', 0.2)       # m/s
        self.declare_parameter('timeout', 30.0)    # s
        self.declare_parameter('counts_per_motor_rev', 48.0)
        self.declare_parameter('gear_ratio', 52.1)
        self.declare_parameter('wheel_radius', 0.075)

        self.target = self.get_parameter('distance').value
        self.speed = abs(self.get_parameter('speed').value) * (1 if self.target >= 0 else -1)
        self.timeout = self.get_parameter('timeout').value
        self.cpr = (self.get_parameter('counts_per_motor_rev').value
                    * self.get_parameter('gear_ratio').value)
        self.r = self.get_parameter('wheel_radius').value

        self.ticks = {'left': None, 'right': None}
        self.rpm = {'left': 0.0, 'right': 0.0}
        self.rpm_samples = {'left': [], 'right': []}
        self.gt = None
        self.odom = None
        for s in ('left', 'right'):
            self.create_subscription(Int64, f'encoders/{s}/ticks',
                                     lambda m, s=s: self.ticks.__setitem__(s, m.data), 10)
            self.create_subscription(Float64, f'encoders/{s}/rpm',
                                     lambda m, s=s: self.rpm.__setitem__(s, m.data), 10)
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_gt, 10)
        self.create_subscription(Odometry, 'diff_drive_controller/odom', self.on_odom, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, 'diff_drive_controller/cmd_vel', 10)

        self.state = 'wait'
        self.t0 = None
        self.stop_count = 0
        self.timer = self.create_timer(0.05, self.step)
        self.get_logger().info('Waiting for encoder, odometry and ground-truth topics...')

    def on_gt(self, m):
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_odom(self, m):
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y)

    def enc_dist(self, side):
        return (self.ticks[side] - self.start_ticks[side]) / self.cpr * 2 * math.pi * self.r

    def send(self, v):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = v
        self.cmd_pub.publish(msg)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step(self):
        if self.state == 'wait':
            if None in self.ticks.values() or self.gt is None or self.odom is None:
                return
            self.start_ticks = dict(self.ticks)
            self.start_gt, self.start_odom = self.gt, self.odom
            self.t0 = self.now()
            self.state = 'drive'
            self.get_logger().info(
                f'Start: L={self.ticks["left"]} R={self.ticks["right"]} ticks, '
                f'pose=({self.gt[0]:.3f}, {self.gt[1]:.3f}). '
                f'Driving {self.target:+.2f} m at {self.speed:+.2f} m/s ...')
        elif self.state == 'drive':
            d = 0.5 * (self.enc_dist('left') + self.enc_dist('right'))
            elapsed = self.now() - self.t0
            if abs(d) >= abs(self.target) or elapsed > self.timeout:
                self.state = 'stop'
                if elapsed > self.timeout:
                    self.get_logger().warn('Timeout! Rover blocked or controller not running?')
                return
            # slow down for the last 10 cm so we do not overshoot
            v = self.speed if abs(self.target) - abs(d) > 0.1 else self.speed * 0.4
            self.send(v)
            if elapsed > 1.5 and v == self.speed:   # steady state
                for s in ('left', 'right'):
                    self.rpm_samples[s].append(self.rpm[s])
        elif self.state == 'stop':
            self.send(0.0)
            self.stop_count += 1
            if self.stop_count > 30:   # ~1.5 s to settle
                self.report()
                self.state = 'done'
                self.timer.cancel()
                raise SystemExit

    def report(self):
        dl, dr = self.enc_dist('left'), self.enc_dist('right')
        tl = self.ticks['left'] - self.start_ticks['left']
        tr = self.ticks['right'] - self.start_ticks['right']
        gt = math.dist(self.gt, self.start_gt) * (1 if self.target >= 0 else -1)
        od = math.dist(self.odom, self.start_odom) * (1 if self.target >= 0 else -1)
        enc = 0.5 * (dl + dr)
        exp_rpm = self.speed / (2 * math.pi * self.r) * 60
        mean = lambda xs: sum(xs) / len(xs) if xs else float('nan')
        rl, rr = mean(self.rpm_samples['left']), mean(self.rpm_samples['right'])
        err = (enc - gt) / gt * 100 if abs(gt) > 1e-6 else float('nan')
        ok = abs(err) < 3.0 and tl * tr > 0 and abs(tl - tr) < 0.05 * max(abs(tl), 1)
        lines = [
            '',
            '================== ENCODER CHECK ==================',
            f' counts per wheel rev : {self.cpr:.1f}   ({self.cpr / (2 * math.pi * self.r):.0f} ticks/m)',
            f' LEFT  encoder        : {tl:+8d} ticks  -> {dl:+.3f} m',
            f' RIGHT encoder        : {tr:+8d} ticks  -> {dr:+.3f} m',
            f' encoder distance     : {enc:+.3f} m',
            f' diff_drive odometry  : {od:+.3f} m',
            f' GAZEBO ground truth  : {gt:+.3f} m',
            f' encoder error        : {err:+.2f} %',
            f' wheel rpm  L / R     : {rl:+.1f} / {rr:+.1f}   (expected {exp_rpm:+.1f} rpm '
            f'at {self.speed:+.2f} m/s)',
            f' RESULT               : {"PASS" if ok else "CHECK!"}',
            '===================================================',
        ]
        self.get_logger().info('\n'.join(lines))


def main():
    rclpy.init()
    node = EncoderCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.send(0.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
