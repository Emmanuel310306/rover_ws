"""
camera_calibrate: measures how the ZED camera is REALLY mounted (tilt down, tilt sideways, height
above the floor) by looking at the floor, and saves it for real_nav.launch.py.

WHY: if the camera points down a little but the software thinks it is level, the floor far away
looks like it rises -> the floor is marked as OBSTACLES (black map, curved/blocked paths, fake
pits). Your stored maps showed exactly this: the floor rose ~17 deg = camera tilted ~17 deg down.

    1. Park the rover on FLAT floor, at least 2 m of EMPTY floor in front of the camera
    2. ros2 launch rover_navigation real_nav.launch.py          (wait ~20 s)
    3. ros2 run rover_navigation camera_calibrate               (2nd terminal)
    4. answer y to save  ->  ~/rover_maps/camera_mount.yaml
    5. Ctrl+C real_nav and start it again (it reads the file), then record a NEW map

Run it again any time to check: it shows the values in use and the measured ones.
cam_x / cam_y (how far forward / sideways the camera sits) cannot be seen from the floor:
they are kept (measure them with a tape: launch real_nav with cam_x:=... cam_y:=...).
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

from rover_navigation.camera_mount import MOUNT_FILE, load_mount, save_mount
from rover_navigation.pit_detector import quat_to_matrix


def fit_floor_plane(p, iters=400, tol=0.02, max_angle=30.0, seed=0):
    """RANSAC: the floor = the biggest flat plane below the camera, roughly facing up (+z).
    p: Nx3 in the camera frame (x forward, z up). Returns (normal n (n_z > 0), d, inliers)
    with n . p + d = 0 on the floor, d = camera height above it."""
    rng = np.random.default_rng(seed)
    best = None
    cos_max = math.cos(math.radians(max_angle))
    for _ in range(iters):
        s = p[rng.integers(0, len(p), 3)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n /= ln
        if n[2] < 0:
            n = -n
        if n[2] < cos_max:
            continue
        d = -n @ s[0]
        if d < 0.1:                       # the floor is BELOW the camera
            continue
        inl = np.abs(p @ n + d) < tol
        if best is None or inl.sum() > best[2].sum():
            best = (n, d, inl)
    if best is None:
        return None
    # refine: least-squares plane through the inliers = direction of least spread (3x3 covariance;
    # NOT np.linalg.svd(q): its N x N matrix needs GBs for 50 000 floor points)
    q = p[best[2]]
    c = q.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((q - c).T))
    n = v[:, 0]
    if n[2] < 0:
        n = -n
    d = -n @ c
    inl = np.abs(p @ n + d) < tol
    return n, d, inl


def floor_check(p, n, d, inl):
    """Is the fitted plane REALLY the floor?  -> (usable, share, below, area, why)
    share: part of the points on it; below: part of the points > 6 cm UNDER it (a real floor has
    ~none: real ZED recordings 0-1 %, a wrong plane across chairs / a desk 20-30 %); area: m2 of
    floor seen (10 cm cells). Real open floor (lab, sand): share 38-100 %, area 5-15 m2."""
    share = float(inl.mean())
    below = float(np.mean(p @ n + d < -0.06))
    area = len(set(map(tuple, np.floor(p[inl][:, :2] / 0.1).astype(int)))) * 0.01
    pitch, roll, h = mount_from_floor(n, d)
    if abs(math.degrees(roll)) > 15 or not 0.15 < h < 1.5:
        return False, share, below, area, 'the plane found is tilted sideways / at an odd height'
    if below > 0.03:
        return False, share, below, area, (f'{100 * below:.0f}% of the points are below the '
                                           'plane found - that is not the floor')
    if share < 0.25 and area < 3.0:
        return False, share, below, area, (f'too little open floor in view ({area:.1f} m2)')
    return True, share, below, area, ''


def mount_from_floor(n, d):
    """Floor normal n (camera frame) + height d -> camera pitch (+ = tilted DOWN), roll, height.
    Mount rotation = Rz(yaw) Ry(pitch) Rx(roll) (static_transform_publisher order): the world
    'up' seen from the camera is (-sin p, cos p sin r, cos p cos r)."""
    pitch = math.asin(max(-1.0, min(1.0, -n[0])))
    roll = math.atan2(n[1], n[2])
    return pitch, roll, d


class Calibrate(Node):
    def __init__(self):
        super().__init__('camera_calibrate')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.clouds = []
        self.imu = []
        self.create_subscription(PointCloud2, '/camera/cloud', self.clouds.append,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, '/zed/zed_node/imu/data', self.imu.append,
                                 qos_profile_sensor_data)


def spin_for(node, seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if until and until():
            return True
    return False


def main():
    rclpy.init()
    n = Calibrate()
    # --frame <name>: camera frame (default zed_camera_link; simulation: camera_link)
    cam = sys.argv[sys.argv.index('--frame') + 1] if '--frame' in sys.argv else 'zed_camera_link'
    print('camera_calibrate: rover on FLAT floor, >= 2 m of EMPTY floor in front of the camera.')
    print('collecting depth points for 3 s ...')
    if not spin_for(n, 30.0, until=lambda: len(n.clouds) >= 1):
        print('NO depth points on /camera/cloud. Is real_nav.launch.py running (wait ~20 s after '
              'starting it) and the ZED plugged into a USB 3 port?')
        return 1
    n.clouds.clear()
    spin_for(n, 3.0)
    pts = []
    for c in n.clouds[-15:]:
        try:
            t = n.tf.lookup_transform(cam, c.header.frame_id, Time())
        except Exception as e:
            print(f'no TF {cam} <- {c.header.frame_id}: {e}')
            return 1
        xyz = point_cloud2.read_points_numpy(c, field_names=('x', 'y', 'z'), skip_nans=True)
        R = quat_to_matrix(t.transform.rotation)
        tr = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
        pts.append(xyz.astype(np.float64) @ R.T + tr)
    p = np.concatenate(pts)
    rng_ = np.linalg.norm(p, axis=1)
    p = p[(rng_ > 0.4) & (rng_ < 3.5)]
    if len(p) > 60000:
        p = p[np.random.default_rng(1).choice(len(p), 60000, replace=False)]
    if len(p) < 300:
        print(f'only {len(p)} depth points 0.4-3.5 m away: point the camera at the floor.')
        return 1
    fit = fit_floor_plane(p)
    if fit is None:
        print('could not find the floor in the depth points (camera blocked? floor out of view?)')
        return 1
    nrm, d, inl = fit
    pitch, roll, height = mount_from_floor(nrm, d)
    rms = float(np.sqrt(np.mean((p[inl] @ nrm + d) ** 2)))

    # what real_nav uses now (TF base_footprint -> zed_camera_link)
    try:
        t = n.tf.lookup_transform('base_footprint', cam, Time())
        q = t.transform.rotation
        cur = {'cam_x': t.transform.translation.x, 'cam_y': t.transform.translation.y,
               'cam_z': t.transform.translation.z,
               'cam_pitch': math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
               'cam_roll': math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))}
    except Exception:
        cur = load_mount()[0]
    imu_pitch = None
    if n.imu:
        q = n.imu[-1].orientation
        imu_pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    print('\n                     in use now        measured from the floor')
    print(f"  tilt DOWN (pitch)  {math.degrees(cur['cam_pitch']):+6.1f} deg        {math.degrees(pitch):+6.1f} deg"
          + (f'   (ZED gyro/accel says {imu_pitch:+.1f} deg)' if imu_pitch is not None else ''))
    print(f"  tilt sideways      {math.degrees(cur['cam_roll']):+6.1f} deg        {math.degrees(roll):+6.1f} deg")
    print(f"  height             {cur['cam_z']:6.3f} m          {height:6.3f} m")
    ok, frac, below, area, why = floor_check(p, nrm, d, inl)
    print(f'  floor: {100 * frac:.0f}% of the points ({area:.1f} m2), flat to {100 * rms:.1f} cm,'
          f' {100 * below:.1f}% of the points below it')
    if not ok:
        print(f'\nNOT USABLE: {why}.\nTurn the rover so >= 2 m of EMPTY, FLAT floor is in '
              'front of the camera (not a wall, chairs or a desk) and run again.')
        return 1
    if imu_pitch is not None and abs(imu_pitch - math.degrees(pitch)) > 3.0:
        print('  NOTE: the gyro/accelerometer tilt differs from the floor tilt by > 3 deg: is the '
              'floor level here? (the floor value is the one that matters for the map)')
    change = max(abs(math.degrees(pitch - cur['cam_pitch'])), abs(math.degrees(roll - cur['cam_roll'])),
                 100 * abs(height - cur['cam_z']) / 2)
    if change < 1.0:
        print('\nThe mount in use is CORRECT (within 1 deg / 2 cm). Nothing to do.')
        return 0

    new = {'cam_x': round(cur['cam_x'], 3), 'cam_y': round(cur['cam_y'], 3),
           'cam_z': round(height, 3), 'cam_pitch': round(pitch, 4), 'cam_roll': round(roll, 4)}
    try:
        ans = input(f'\nSave this to {MOUNT_FILE}? [Y/n] ').strip().lower()
    except EOFError:
        ans = 'n'
    if ans not in ('', 'y', 'yes'):
        print('not saved. To use it for one run:\n  ros2 launch rover_navigation real_nav.launch.py '
              + ' '.join(f'{k}:={v}' for k, v in new.items()))
        return 0
    save_mount(new)
    print(f'SAVED. Now:\n  1. Ctrl+C real_nav, start it again (it prints "camera mount ... from '
          f'camera_mount.yaml")\n  2. maps recorded BEFORE this have the floor as obstacles: drive '
          f'once to record a NEW map, then use stored_map:=last')
    return 0


def run():
    try:
        code = main()
    except KeyboardInterrupt:
        code = 1
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    run()
