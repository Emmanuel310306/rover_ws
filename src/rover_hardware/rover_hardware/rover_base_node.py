"""
rover_base_node: bridge between ROS 2 and the Arduino Mega (firmware/rover_base/rover_base.ino).

It uses the SAME topic names as the Gazebo simulation, so teleop, RViz and encoder_monitor
work unchanged on the real rover.

Subscribes
    /diff_drive_controller/cmd_vel   geometry_msgs/TwistStamped   (teleop / navigation)
    /actuator/command                std_msgs/String  extend | retract | home | stop | 0..100 (%)
Publishes
    /actuator/position  std_msgs/Float32   0.0 = fully retracted .. 1.0 = fully extended (estimate)
    /actuator/state     std_msgs/String    extending | retracting | stopped
    /encoders/left/ticks, /encoders/right/ticks   std_msgs/Int64
    /joint_states                                  wheel angles (RViz wheels turn)
    /diff_drive_controller/odom   nav_msgs/Odometry + TF odom -> base_footprint
Serial protocol: see the top of rover_base.ino
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Int64, String
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


class RoverBase(Node):
    def __init__(self):
        super().__init__('rover_base')
        p = self.declare_parameter
        p('port', '/dev/ttyACM0')
        p('baud', 115200)
        p('counts_per_motor_rev', 48.0)
        p('gear_ratio', 52.1)
        p('counts_per_wheel_rev', 0.0)   # > 0: encoder counts for ONE wheel turn (measured),
                                         # used instead of counts_per_motor_rev x gear_ratio
        p('wheel_radius', 0.075)
        # encoder distance x this = real distance. Set LIVE by wheel_scale (compares the encoder
        # distance with the ZED camera's while driving straight) and saved for the next start.
        p('distance_scale', 1.0)
        p('wheel_separation', 0.52)
        p('max_wheel_speed', 9.84)       # rad/s (94 rpm)
        p('cmd_timeout', 0.5)            # s
        p('publish_tf', True)
        p('odom_frame', 'odom')          # wheel odometry frame ('wheel_odom' when the camera gives odom)
        # Rover drives BACKWARD on 'forward' AND turns RIGHT on 'left'? -> invert_drive: true
        # (reverses both motor sides and both encoders together, no Arduino re-upload needed)
        p('invert_drive', False)
        # Forward is right but 'j' (left) turns RIGHT? The Arduino's LEFT driver + encoder are on
        # the rover's RIGHT side -> swap_sides: true (swaps commands AND encoder counts)
        p('swap_sides', False)

        g = lambda n: self.get_parameter(n).value
        self.cpr = g('counts_per_wheel_rev') if g('counts_per_wheel_rev') > 0 else \
            g('counts_per_motor_rev') * g('gear_ratio')
        self.r = g('wheel_radius')
        self.scale = float(g('distance_scale'))
        self.add_on_set_parameters_callback(self.on_params)
        self.sep = g('wheel_separation')
        self.max_w = g('max_wheel_speed')
        self.cmd_timeout = g('cmd_timeout')
        self.publish_tf = g('publish_tf')
        self.odom_frame = g('odom_frame')
        self.sign = -1.0 if g('invert_drive') else 1.0
        self.swap = bool(g('swap_sides'))

        self.ser = None
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)          # target wheel speeds rad/s (left, right)
        self.last_cmd_time = 0.0
        self.ticks = None
        self.prev_ticks = None
        self.x = self.y = self.th = 0.0
        self.prev_time = None

        self.pub_tl = self.create_publisher(Int64, 'encoders/left/ticks', 10)
        self.pub_tr = self.create_publisher(Int64, 'encoders/right/ticks', 10)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_odom = self.create_publisher(Odometry, 'diff_drive_controller/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TwistStamped, 'diff_drive_controller/cmd_vel', self.on_cmd, 10)
        # linear actuator (SmartElex 15D on the Arduino)
        self.pub_act_pos = self.create_publisher(Float32, 'actuator/position', 10)
        self.pub_act_state = self.create_publisher(String, 'actuator/state', 10)
        self.create_subscription(String, 'actuator/command', self.on_actuator, 10)
        self.act_state = None

        self.create_timer(0.05, self.send_cmd)      # 20 Hz to Arduino
        self.last_odom_time = 0.0
        self.wheel_ang = (0.0, 0.0)
        self.create_timer(0.2, self.hold_pose)      # RViz pose while no Arduino data
        self.running = True
        threading.Thread(target=self.serial_loop, daemon=True).start()
        self.get_logger().info(
            f'counts per wheel rev = {self.cpr:.1f}, distance scale = {self.scale:.3f}, '
            f'port = {g("port")}'
            + ('  [invert_drive: forward/back and left/right reversed]' if self.sign < 0 else '')
            + ('  [swap_sides: Arduino left/right = rover right/left]' if self.swap else ''))

    def on_params(self, params):
        """distance_scale can be changed while running (wheel_scale does it)."""
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'distance_scale':
                v = float(prm.value)
                if not 0.5 <= v <= 1.5:
                    return SetParametersResult(successful=False, reason='must be 0.5 .. 1.5')
                self.get_logger().info(f'distance scale {self.scale:.3f} -> {v:.3f}')
                self.scale = v
        return SetParametersResult(successful=True)

    # ---------------- commands -> Arduino ----------------
    def on_cmd(self, msg: TwistStamped):
        v, w = msg.twist.linear.x, msg.twist.angular.z
        wl = (v - w * self.sep / 2.0) / self.r
        wr = (v + w * self.sep / 2.0) / self.r
        # keep the turn shape if one side would exceed the motor limit
        k = max(abs(wl), abs(wr), self.max_w) / self.max_w
        self.cmd = (wl / k, wr / k)
        self.last_cmd_time = time.monotonic()

    def on_actuator(self, msg: String):
        c = msg.data.strip().lower()
        serial_cmd = {'extend': 'A E', 'dig': 'A E', 'retract': 'A R', 'dump': 'A R',
                      'home': 'A H', 'stop': 'A S'}.get(c)
        if serial_cmd is None:
            try:
                serial_cmd = f'A {min(max(float(c), 0.0), 100.0):.0f}'
            except ValueError:
                self.get_logger().warn(f"actuator: unknown command '{msg.data}' "
                                       '(extend / retract / home / stop / 0-100)')
                return
        self.get_logger().info(f"actuator: {c}  -> Arduino '{serial_cmd}'")
        self.write(serial_cmd + '\n')

    def on_actuator_line(self, pos, moving):
        self.pub_act_pos.publish(Float32(data=pos / 100.0))
        state = {1: 'extending', -1: 'retracting'}.get(moving, 'stopped')
        self.pub_act_state.publish(String(data=state))
        if state != self.act_state:
            self.get_logger().info(f'actuator {state} ({pos} %)')
            self.act_state = state

    def send_cmd(self):
        if time.monotonic() - self.last_cmd_time > self.cmd_timeout:
            self.cmd = (0.0, 0.0)
        tps = [self.sign * c / (2 * math.pi) * self.cpr for c in self.cmd]   # rad/s -> ticks/s
        if self.swap:                       # Arduino 'left' = rover's right side
            tps.reverse()
        self.write(f'V {tps[0]:.1f} {tps[1]:.1f}\n')

    def write(self, text):
        with self.lock:
            if self.ser is None:
                return
            try:
                self.ser.write(text.encode())
            except Exception as e:  # unplugged
                self.get_logger().warn(f'serial write failed: {e}')
                self.close()

    def close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    # ---------------- Arduino -> ROS ----------------
    def serial_loop(self):
        port, baud = self.get_parameter('port').value, self.get_parameter('baud').value
        while self.running and rclpy.ok():
            if self.ser is None:
                if serial is None:
                    self.get_logger().error('python3-serial missing: sudo apt install python3-serial')
                    return
                try:
                    s = serial.Serial(port, baud, timeout=0.2)
                    time.sleep(2.0)            # the Mega resets when the port opens
                    s.reset_input_buffer()
                    s.write(b'R\n')            # encoders start from 0
                    with self.lock:
                        self.ser = s
                    self.prev_ticks = None
                    self.get_logger().info(f'Connected to Arduino on {port}')
                except Exception as e:
                    hint = ''
                    if 'busy' in str(e).lower():
                        hint = ('  -> another program is using the port: CLOSE the Arduino '
                                'Serial Monitor / stop the other ROS launch')
                    elif 'No such file' in str(e):
                        hint = '  -> Arduino not plugged in? check:  ls /dev/ttyACM*'
                    self.get_logger().warn(f'Cannot open {port} ({e}); retrying...{hint}',
                                           throttle_duration_sec=5.0)
                    time.sleep(1.0)
                    continue
            try:
                line = self.ser.readline().decode(errors='ignore').strip()
            except Exception as e:
                self.get_logger().warn(f'serial read failed: {e}')
                with self.lock:
                    self.close()
                continue
            if line.startswith('E '):
                parts = line.split()
                if len(parts) >= 3:
                    try:
                        a, b = int(parts[1]), int(parts[2])
                        if self.swap:       # Arduino 'left' = rover's right side
                            a, b = b, a
                        self.on_ticks(int(self.sign * a), int(self.sign * b))
                    except ValueError:
                        pass
            elif line.startswith('A '):
                parts = line.split()
                if len(parts) >= 3:
                    try:
                        self.on_actuator_line(int(parts[1]), int(parts[2]))
                    except ValueError:
                        pass
            elif line.startswith('#'):
                self.get_logger().info(f'Arduino: {line}')

    def on_ticks(self, tl, tr):
        now = self.get_clock().now()
        self.pub_tl.publish(Int64(data=tl))
        self.pub_tr.publish(Int64(data=tr))

        self.wheel_ang = (tl / self.cpr * 2 * math.pi, tr / self.cpr * 2 * math.pi)
        self.publish_wheels(now)

        # wheel odometry
        t = now.nanoseconds * 1e-9
        if self.prev_ticks is None:
            self.prev_ticks, self.prev_time = (tl, tr), t
            return
        dt = max(t - self.prev_time, 1e-3)
        max_ticks = 3.0 * self.max_w / (2 * math.pi) * self.cpr * dt + 50   # 3x top speed
        if max(abs(tl - self.prev_ticks[0]), abs(tr - self.prev_ticks[1])) > max_ticks:
            # Arduino restarted (USB re-plug, upload, battery dip): counts jumped back to 0.
            # Not a real movement -> keep the rover where it is.
            self.get_logger().warn('encoder counts jumped (Arduino restarted?) - ignored')
            self.prev_ticks, self.prev_time = (tl, tr), t
            return
        dl = (tl - self.prev_ticks[0]) / self.cpr * 2 * math.pi * self.r * self.scale
        dr = (tr - self.prev_ticks[1]) / self.cpr * 2 * math.pi * self.r * self.scale
        self.prev_ticks, self.prev_time = (tl, tr), t
        ds, dth = (dl + dr) / 2.0, (dr - dl) / self.sep
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th += dth
        self.last_odom_time = time.monotonic()
        self.publish_pose(now, ds / dt, dth / dt)

    def publish_wheels(self, now):
        ang_l, ang_r = self.wheel_ang
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = ['left_front_wheel_joint', 'left_back_wheel_joint',
                   'right_front_wheel_joint', 'right_back_wheel_joint']
        js.position = [ang_l, ang_l, ang_r, ang_r]
        self.pub_js.publish(js)

    def hold_pose(self):
        # No encoder data (Arduino not connected / port busy): keep publishing the last pose,
        # so RViz still shows the rover in the start zone instead of a misplaced model.
        if time.monotonic() - self.last_odom_time > 0.5:
            now = self.get_clock().now()
            self.publish_wheels(now)
            self.publish_pose(now, 0.0, 0.0)

    def publish_pose(self, now, vx, wz):
        qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)
        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id = self.odom_frame
        od.child_frame_id = 'base_footprint'
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x = vx
        od.twist.twist.angular.z = wz
        # uncertainty, used when the wheels are fused with the camera (EKF):
        # forward speed = fair (wheels slip / spin on sand, encoder scale may be off: the CAMERA
        # is the main distance source, 23-Dec: real rover stopped short of where RViz showed it),
        # sideways = 0 (wheels can't slide sideways),
        # turning speed = POOR (4-wheel skid steering slips when it turns)
        c = [0.0] * 36
        c[0], c[7], c[14], c[21], c[28], c[35] = 0.04, 0.001, 1e3, 1e3, 1e3, 0.5
        od.twist.covariance = c
        p = [0.0] * 36
        p[0], p[7], p[14], p[21], p[28], p[35] = 0.05, 0.05, 1e3, 1e3, 1e3, 0.5
        od.pose.covariance = p
        self.pub_odom.publish(od)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = 'base_footprint'
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf.sendTransform(tf)

    def shutdown(self):
        self.running = False
        self.write('S\n')
        time.sleep(0.05)
        with self.lock:
            self.close()


def main():
    rclpy.init()
    node = RoverBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
