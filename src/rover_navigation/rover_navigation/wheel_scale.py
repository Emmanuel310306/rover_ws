"""
wheel_scale: makes the ENCODER distance agree with the ZED CAMERA's (the camera is the reference).

WHY (23-Dec): in RViz the rover reached the end of the arena while the real rover had stopped
before it - the encoders said it had driven further than it really had (wheel slip on sand,
encoder counts per wheel turn / wheel radius not exact). Small errors grow over the 9 m arena.

Started by real_nav.launch.py. While the rover drives STRAIGHT it adds up how far the encoders
say it went and how far the ZED camera's own tracking says it went. After every few metres:
    distance_scale = camera distance / encoder distance
If that differs from the scale in use by more than 2 %, rover_base's distance_scale is changed
LIVE (encoder odometry x scale) and saved to ~/rover_maps/wheel_scale.yaml, so the next start
begins with it. Ignored: turning, standing still, camera jumps (re-localising) and a frozen camera
(lost tracking).
The file remembers the encoder settings it was measured with; change counts_per_wheel_rev or
wheel_radius in rover_base.yaml and it starts again from 1.0.

TAPE MEASURE WINS (27-Dec): after `ros2 run rover_navigation calibrate_distance` (rover driven,
real distance measured with a tape) the file says `measured_by: tape`. Then this node only CHECKS
(logs encoder vs camera distance) and never changes the scale - the tape is the truth, the camera
can be wrong too. The file may then also say `camera_distance: false` (camera distance was off by
more than 5 %): real_nav then uses the camera only for turning, not for distance.

    log:  wheel_scale: encoders 3.62 m, camera 3.10 m -> encoders count 17 % too far:
          distance scale 1.000 -> 0.856 (saved)
"""
import math
import os
import time
from collections import deque

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParamMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

SCALE_FILE = os.path.expanduser('~/rover_maps/wheel_scale.yaml')


def encoder_settings(rover_base_yaml):
    """(counts per wheel rev, wheel radius) from rover_base.yaml."""
    with open(rover_base_yaml) as f:
        p = (yaml.safe_load(f) or {}).get('rover_base', {}).get('ros__parameters', {})
    cpr = float(p.get('counts_per_wheel_rev', 0.0) or 0.0)
    if cpr <= 0:
        cpr = float(p.get('counts_per_motor_rev', 48.0)) * float(p.get('gear_ratio', 52.1))
    return cpr, float(p.get('wheel_radius', 0.075))


def saved_calibration(cpr, radius):
    """The saved distance calibration if it was measured with these encoder settings:
    {'scale', 'note', 'tape' (measured with a tape measure), 'camera_distance' (camera distance
    is right -> fuse it)}."""
    out = {'scale': 1.0, 'tape': False, 'camera_distance': True,
           'note': 'not measured yet (wheel_scale measures it while driving straight; '
                   'better: ros2 run rover_navigation calibrate_distance)'}
    if not os.path.isfile(SCALE_FILE):
        return out
    try:
        with open(SCALE_FILE) as f:
            d = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        out['note'] = 'saved file unreadable - measuring again'
        return out
    if abs(float(d.get('counts_per_wheel_rev', 0)) - cpr) > 0.5 or \
            abs(float(d.get('wheel_radius', 0)) - radius) > 1e-4:
        out['note'] = 'encoder settings changed since it was measured -> measuring again from 1.0'
        return out
    s = float(d.get('distance_scale', 1.0))
    if not 0.5 <= s <= 1.5:
        out['note'] = 'saved value out of range - measuring again'
        return out
    out['scale'] = s
    if d.get('measured_by') == 'tape':
        out['tape'] = True
        out['camera_distance'] = bool(d.get('camera_distance', True))
        out['note'] = f"measured with the TAPE on {d.get('measured', '?')} (calibrate_distance)"
    else:
        out['note'] = f"measured against the camera on {d.get('measured', '?')}"
    return out


def load_scale(cpr, radius):
    """(scale, note): the saved scale if it was measured with these encoder settings."""
    c = saved_calibration(cpr, radius)
    return c['scale'], c['note']


def save_scale(scale, cpr, radius, metres):
    os.makedirs(os.path.dirname(SCALE_FILE), exist_ok=True)
    tmp = SCALE_FILE + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# encoder distance x distance_scale = real distance (camera-measured by '
                'wheel_scale).\n# Delete this file to measure again from 1.0.\n')
        yaml.safe_dump({'distance_scale': round(float(scale), 4),
                        'counts_per_wheel_rev': round(float(cpr), 2),
                        'wheel_radius': float(radius),
                        'measured_over_m': round(float(metres), 1),
                        'measured': time.strftime('%Y-%m-%d %H:%M')}, f, sort_keys=False)
    os.replace(tmp, SCALE_FILE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class WheelScale(Node):
    def __init__(self):
        super().__init__('wheel_scale')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.scale = float(g('start_scale', 1.0))       # the scale rover_base starts with
        self.cpr = float(g('counts_per_wheel_rev', 2500.8))
        self.radius = float(g('wheel_radius', 0.075))
        self.every = float(g('update_every', 3.0))      # m of camera distance between updates
        self.window = float(g('window', 15.0))          # m: use the last this-many metres
        self.min_change = float(g('min_change', 0.02))  # relative change worth applying
        self.save = bool(g('save', True))
        self.wheel = None        # (x, y) encoder odometry (already x self.scale)
        self.cam = None          # (x, y, yaw, t) ZED odometry
        self.prev = None
        self.seg_w = self.seg_c = 0.0                   # current straight segment (raw enc, cam)
        self.segs = deque()                             # accepted (raw enc, cam) segments
        self.since = 0.0                                # camera metres since the last update
        self.total = 0.0
        self.create_subscription(Odometry, g('wheel_odom_topic', '/wheel/odom'),
                                 self.on_wheel, 20)
        self.create_subscription(Odometry, g('camera_odom_topic', '/zed/zed_node/odom'),
                                 self.on_cam, qos_profile_sensor_data)
        self.cli = self.create_client(SetParameters, g('rover_base_node', '/rover_base') +
                                      '/set_parameters')
        self.create_timer(0.2, self.step)
        self.get_logger().info(f'comparing encoder distance with the ZED camera (scale now '
                               f'{self.scale:.3f})')

    def on_wheel(self, m):
        self.wheel = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_cam(self, m):
        self.cam = (m.pose.pose.position.x, m.pose.pose.position.y,
                    yaw_of(m.pose.pose.orientation), time.monotonic())

    def end_segment(self):
        w, c = self.seg_w, self.seg_c
        self.seg_w = self.seg_c = 0.0
        if w < 0.5 or c < 0.3:
            return                                      # too short to trust
        r = c / w
        if not 0.6 <= r <= 1.4:
            self.get_logger().info(f'straight drive ignored: encoders {w:.2f} m, camera '
                                   f'{c:.2f} m (too different - camera lost / wheels stuck?)')
            return
        self.segs.append((w, c))
        self.since += c
        self.total += c
        while sum(s[1] for s in self.segs) - self.segs[0][1] >= self.window:
            self.segs.popleft()
        if self.since >= self.every:
            self.since = 0.0
            self.update()

    def update(self):
        w = sum(s[0] for s in self.segs)
        c = sum(s[1] for s in self.segs)
        tape = saved_calibration(self.cpr, self.radius)
        if tape['tape']:          # calibrate_distance measured it with a tape: only check
            self.scale = tape['scale']
            self.get_logger().info(
                f'encoders {w * self.scale:.2f} m, camera {c:.2f} m (scale {self.scale:.3f} '
                f'from the tape measure - kept; ros2 run rover_navigation calibrate_distance '
                f'to check it)')
            return
        new = min(1.4, max(0.6, c / w))
        pct = (1.0 / new - 1.0) * 100.0
        how = f'{abs(pct):.0f} % too ' + ('far' if pct > 0 else 'short')
        if abs(new - self.scale) / self.scale < self.min_change:
            self.get_logger().info(f'encoders {w * self.scale:.2f} m, camera {c:.2f} m: scale '
                                   f'{self.scale:.3f} still right')
            return
        self.get_logger().warn(f'encoders {w * self.scale:.2f} m, camera {c:.2f} m -> encoders '
                               f'count {how}: distance scale {self.scale:.3f} -> {new:.3f}'
                               + (' (saved)' if self.save else ''))
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name='distance_scale', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(new)))]
        if self.cli.service_is_ready():
            self.cli.call_async(req)
        else:
            self.get_logger().warn('rover_base not reachable - scale not applied')
            return
        self.scale = new
        if self.save:
            save_scale(new, self.cpr, self.radius, self.total)

    def step(self):
        if self.wheel is None or self.cam is None:
            return
        now = time.monotonic()
        cur = (self.wheel, self.cam)
        prev, self.prev = self.prev, cur
        if prev is None:
            return
        (wx, wy), (cx, cy, cyaw, ct) = cur
        (pwx, pwy), (pcx, pcy, pcyaw, _) = prev
        dw = math.hypot(wx - pwx, wy - pwy) / self.scale   # raw encoder metres
        dc = math.hypot(cx - pcx, cy - pcy)
        dyaw = abs(math.atan2(math.sin(cyaw - pcyaw), math.cos(cyaw - pcyaw)))
        straight = dyaw < 0.02                             # < 0.1 rad/s
        moving = dw > 0.01
        cam_ok = now - ct < 0.5 and dc < 0.3 and not (dw > 0.03 and dc < 0.2 * dw)
        if straight and moving and cam_ok:
            self.seg_w += dw
            self.seg_c += dc
        elif not cam_ok and moving:
            self.seg_w = self.seg_c = 0.0                  # camera jumped / froze: drop it
        else:
            self.end_segment()                             # turning or stopped


def main():
    rclpy.init()
    n = WheelScale()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
