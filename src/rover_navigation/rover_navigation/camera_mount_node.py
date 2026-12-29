"""
camera_mount: publishes WHERE the ZED sits on the rover (TF base_footprint -> zed_camera_link) and,
at every start, MEASURES its tilt + height from the floor in front of it (auto calibration).

Started by real_nav.launch.py. The rover stands in the Starting zone facing the Excavation zone,
so the camera sees metres of open arena floor: a plane is fitted to the floor in the first depth
images -> camera tilt down (pitch), sideways tilt (roll), height. If that is plausible, the TF is
updated and saved to ~/rover_maps/camera_mount.yaml (next start begins with it). If the floor is
not clearly visible (something in front of the camera, no depth), the saved values are kept.
Mapping / Nav2 start only after this ("CAMERA MOUNT READY" in the log).

A WRONG tilt makes the far floor look like a wall (all-black maps, curved / blocked paths) - this
was the 22/23-Dec "calibration issue" (camera ~17 deg down, software thought level).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from rover_navigation.camera_calibrate import fit_floor_plane, floor_check, mount_from_floor
from rover_navigation.camera_mount import DEFAULTS, save_mount
from rover_navigation.pit_detector import quat_to_matrix
from rover_navigation import zed_names


def depth_to_points(img, info, step=6, max_depth=4.0):
    """Depth image (32FC1 m or 16UC1 mm) + CameraInfo -> Nx3 points in the image's optical frame."""
    if img.encoding == '32FC1':
        d = np.frombuffer(img.data, np.float32 if not img.is_bigendian else '>f4')
        d = d.reshape(img.height, img.step // 4)[:, :img.width]
    elif img.encoding in ('16UC1', 'mono16'):
        d = np.frombuffer(img.data, np.uint16 if not img.is_bigendian else '>u2')
        d = d.reshape(img.height, img.step // 2)[:, :img.width].astype(np.float32) / 1000.0
    else:
        return np.zeros((0, 3))
    v, u = np.mgrid[0:img.height:step, 0:img.width:step]
    z = d[v, u].astype(np.float64)
    ok = np.isfinite(z) & (z > 0.3) & (z < max_depth)
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    z, u, v = z[ok], u[ok], v[ok]
    return np.c_[(u - cx) * z / fx, (v - cy) * z / fy, z]


class CameraMount(Node):
    def __init__(self):
        super().__init__('camera_mount')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.m = {k: float(g(k, v)) for k, v in DEFAULTS.items()}
        self.base = g('base_frame', 'base_footprint')
        self.cam = g('camera_frame', 'zed_camera_link')
        self.auto = g('auto_calibrate', True)
        self.save = g('save', True)
        self.do_tf = g('publish_tf', True)
        self.frames = g('frames', 8)
        self.timeout = g('timeout', 40.0)
        self.max_change = g('max_change_deg', 8.0)     # bigger jump than this -> something odd
        self.had_file = g('calibrated_before', False)
        self.stb = StaticTransformBroadcaster(self) if self.do_tf else None
        self.publish_tf()
        self.done = False
        # tag_align: the rover may face a wall at first -> measure only after it has turned
        self.waiting = g('wait_for_align', False)
        if self.waiting:
            self.create_subscription(
                PoseWithCovarianceStamped, '/arena_align/pose', self.on_aligned,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if not self.auto:
            if not self.waiting:
                self.ready('auto calibration off - using the saved / given values')
            return
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info = None
        self.pts = []
        self.subs = [
            self.create_subscription(CameraInfo, g('camera_info_topic', zed_names.rgb_info()),
                                     lambda m: setattr(self, 'info', m), qos_profile_sensor_data),
            self.create_subscription(Image, g('depth_topic', '/zed/zed_node/depth/depth_registered'),
                                     self.on_depth, qos_profile_sensor_data)]
        self.t_start = self.get_clock().now()
        self.create_timer(1.0, self.check_timeout)
        self.get_logger().info('measuring the camera tilt + height from the floor in front ...')

    def on_aligned(self, _):
        if not self.waiting:
            return
        self.waiting = False
        self.t_start = self.get_clock().now()
        if not self.auto:
            self.ready('auto calibration off - using the saved / given values')

    def publish_tf(self):
        if not self.do_tf:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.base, self.cam
        t.transform.translation.x, t.transform.translation.y = self.m['cam_x'], self.m['cam_y']
        t.transform.translation.z = self.m['cam_z']
        p, r = self.m['cam_pitch'], self.m['cam_roll']       # q = Ry(pitch) * Rx(roll)
        cp, sp, cr, sr = math.cos(p / 2), math.sin(p / 2), math.cos(r / 2), math.sin(r / 2)
        t.transform.rotation.w, t.transform.rotation.x = cp * cr, cp * sr
        t.transform.rotation.y, t.transform.rotation.z = sp * cr, -sp * sr
        self.stb.sendTransform(t)

    def describe(self, m):
        return (f"tilt down {math.degrees(m['cam_pitch']):.1f} deg, sideways "
                f"{math.degrees(m['cam_roll']):.1f} deg, height {m['cam_z']:.3f} m")

    def ready(self, why):
        self.done = True
        self.get_logger().info(f'CAMERA MOUNT READY: {self.describe(self.m)}  ({why})')

    def check_timeout(self):
        if not self.done and not self.waiting and (self.get_clock().now() - self.t_start).nanoseconds * 1e-9 > self.timeout:
            self.stop_listening()
            self.ready(f'no depth images for {self.timeout:.0f} s - kept the saved values')

    def stop_listening(self):
        for s in getattr(self, 'subs', []):
            self.destroy_subscription(s)
        self.subs = []

    def on_depth(self, img):
        if self.done or self.waiting or self.info is None:
            return
        try:
            t = self.tf.lookup_transform(self.cam, img.header.frame_id, Time())
        except Exception:
            return                                         # camera's own frames not there yet
        p = depth_to_points(img, self.info)
        if len(p) < 200:
            return
        R = quat_to_matrix(t.transform.rotation)
        tr = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
        self.pts.append(p @ R.T + tr)
        if len(self.pts) >= self.frames:
            self.stop_listening()
            self.measure(np.concatenate(self.pts))

    def measure(self, p):
        if len(p) > 60000:
            p = p[np.random.default_rng(1).choice(len(p), 60000, replace=False)]
        fit = fit_floor_plane(p)
        if fit is None:
            return self.ready('floor NOT found in front of the camera - kept the saved values')
        n, d, inl = fit
        pitch, roll, h = mount_from_floor(n, d)
        ok, frac, below, area, why = floor_check(p, n, d, inl)
        new = dict(self.m, cam_pitch=pitch, cam_roll=roll, cam_z=h)
        self.get_logger().info(f'floor measured: {self.describe(new)} ({100 * frac:.0f}% of the '
                               f'points are floor, {area:.1f} m2, {100 * below:.0f}% below it)')
        if not ok:
            return self.ready(f'NOT the floor / not enough floor in view: {why} (chairs, a wall '
                              'or a rock right in front?) - kept the ' + (
                                  'saved values' if self.had_file else 'default values'))
        dp = abs(math.degrees(pitch - self.m['cam_pitch']))
        dr = abs(math.degrees(roll - self.m['cam_roll']))
        dh = abs(h - self.m['cam_z'])
        if self.had_file and (max(dp, dr) > self.max_change or dh > 0.10):
            self.get_logger().warn(
                f'measured mount differs a lot from the saved one ({dp:.1f} deg / {dh * 100:.0f} cm)'
                ' - kept the saved values. Camera moved? Check it, then: ros2 run rover_navigation '
                'camera_calibrate')
            return self.ready('kept the saved values')
        if max(dp, dr) < 0.5 and dh < 0.01:
            return self.ready('saved values confirmed')
        self.m = new
        self.publish_tf()
        if self.save:
            save_mount(self.m, by='real_nav auto calibration')
        self.ready('CALIBRATED now' + (' and saved' if self.save else ''))


def main():
    rclpy.init()
    n = CameraMount()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
