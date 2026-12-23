"""
pit_detector: finds FLOOR HAZARDS in front of the rover with the depth camera:
  * PIT HOLES (and drop-offs) - the floor goes DOWN
  * LOW OBSTACLES: a brick lying flat (6.5 cm), small rocks - too small for obstacles_detection,
    which ignores clusters of < 20 depth points (a flat brick 2 m away gives ~5-8)

A pit: the camera looks into the hole and sees points BELOW the floor. Each such point means:
along that line of sight, from where the line passes the floor level down to the point, there is
NO floor -> that stretch is part of a hole. A low obstacle: points 5-40 cm ABOVE the floor.
Those cells are published as obstacle points (at 0.2 m height) on /camera/hazards; Nav2's
costmaps (STVL, source camera_hazards) mark them like a rock, so the straight-line planner goes
around them.

The floor level is measured live from the depth points (a plane fitted to the floor near the
rover), so the rover rocking on a bump does not create fake pits / obstacles.

    in : /camera/cloud     depth points (any frame, from vslam.launch.py)
    out: /camera/hazards   pit + low-obstacle cells, frame base_footprint, z = 0.2 m

Needs a CORRECT camera mount (ros2 run rover_navigation camera_calibrate) - with a tilted camera
the far floor looks like a wall / a pit.
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit_floor(p, band, max_tilt):
    """Robust plane z = a*x + b*y + c through the floor points (|z| < band). None = not enough."""
    s = np.abs(p[:, 2]) < band
    if s.sum() < 40:
        return None
    q = p[s]
    for _ in range(4):
        A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
        coef, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
        res = q[:, 2] - A @ coef
        keep = np.abs(res) < 0.03
        if keep.sum() < 40:
            return None
        q = q[keep]
    a, b, c = coef
    if math.degrees(math.atan(math.hypot(a, b))) > max_tilt or abs(c) > band:
        return None
    return a, b, c


def cells_with(points, cell, min_points):
    """Keep points whose cell (size cell) holds >= min_points of them (noise filter)."""
    if len(points) == 0:
        return points
    ij = np.floor(points[:, :2] / cell).astype(np.int64)
    _, inv, cnt = np.unique(ij, axis=0, return_inverse=True, return_counts=True)
    return points[cnt[inv.reshape(-1)] >= min_points]


def find_bumps(p, plane, bump=0.05, max_bump=0.4, max_range=2.5, cell=0.1, min_points=2,
               min_share=0.5):
    """Low obstacles: points bump..max_bump above the floor plane -> cell centres Mx2.
    A cell counts only if >= min_points of its points AND >= min_share of all its points are
    that high (depth noise lifts a few floor points, an obstacle lifts most of them)."""
    a, b, c = plane if plane is not None else (0.0, 0.0, 0.0)
    p = p[np.hypot(p[:, 0], p[:, 1]) <= max_range]
    if len(p) == 0:
        return np.zeros((0, 2))
    h = p[:, 2] - (a * p[:, 0] + b * p[:, 1] + c)
    near = h < max_bump                                   # floor + low things (not walls above)
    p, h = p[near], h[near]
    ij = np.floor(p[:, :2] / cell).astype(np.int64)
    _, inv, cnt = np.unique(ij, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    hi = h > bump
    cnt_hi = np.bincount(inv, weights=hi, minlength=len(cnt))
    keep = (cnt_hi >= min_points) & (cnt_hi >= min_share * cnt)
    up = p[hi & keep[inv]]
    if len(up) == 0:
        return np.zeros((0, 2))
    cells = np.unique(np.floor(up[:, :2] / (cell / 2)).astype(np.int64), axis=0)
    return (cells + 0.5) * (cell / 2)


def find_pits(p, cam, depth=0.08, min_range=0.4, max_range=3.0, cell=0.1, min_points=3,
              band=0.15, max_tilt=8.0, step=0.05, bump=None):
    """p: Nx3 points in the base frame (z up, floor ~ 0), cam: camera origin in that frame.
    Returns (hole cell centres Mx2, floor plane (a, b, c) or None); with bump=<m> the hole cells
    also include low obstacles (points bump..0.4 m above the floor)."""
    r = np.hypot(p[:, 0], p[:, 1])
    p = p[(r >= min_range) & (r <= max_range) & (p[:, 0] > 0.0) & (p[:, 2] > -2.0)]
    if len(p) == 0:
        return np.zeros((0, 2)), None
    plane = fit_floor(p, band, max_tilt)
    a, b, c = plane if plane is not None else (0.0, 0.0, 0.0)
    bumps = find_bumps(p, plane, bump, max_range=min(max_range, 2.5), cell=cell) \
        if bump else np.zeros((0, 2))
    holes, plane = _holes(p, cam, a, b, c, plane, depth, cell, min_points, step)
    return (np.concatenate([holes, bumps]) if len(bumps) else holes), plane


def _holes(p, cam, a, b, c, plane, depth, cell, min_points, step):
    below = p[p[:, 2] - (a * p[:, 0] + b * p[:, 1] + c) < -depth]
    if len(below) == 0:
        return np.zeros((0, 2)), plane
    # noise filter: a hole needs several below-floor points in the same cell
    below = cells_with(below, cell, min_points)
    if len(below) == 0:
        return np.zeros((0, 2)), plane
    # line of sight camera -> point: where it passes the floor level, the floor is missing
    d = below - cam
    den = d[:, 2] - a * d[:, 0] - b * d[:, 1]
    s = (a * cam[0] + b * cam[1] + c - cam[2]) / np.where(np.abs(den) < 1e-9, -1e-9, den)
    s = np.clip(s, 0.0, 1.0)
    start = cam[:2] + s[:, None] * d[:, :2]          # floor-level crossing (edge of the hole)
    seg = below[:, :2] - start
    n = np.maximum(1, np.ceil(np.hypot(seg[:, 0], seg[:, 1]) / step).astype(int))
    pts = [below[:, :2]]
    for k in range(int(n.max()) + 1):
        f = np.minimum(k / n, 1.0)[:, None]
        pts.append(start + f * seg)
    holes = np.concatenate(pts)
    cells = np.unique(np.floor(holes / (cell / 2)).astype(np.int64), axis=0)
    return (cells + 0.5) * (cell / 2), plane


class PitDetector(Node):
    def __init__(self):
        super().__init__('pit_detector')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.base = g('base_frame', 'base_footprint')
        self.depth = g('pit_depth', 0.08)         # m below the floor = hole  <-- TUNE
        self.bump = g('bump_height', 0.05)        # m above the floor = low obstacle (0 = off)
        self.max_range = g('max_range', 3.0)      # m, farther the floor is too noisy
        self.min_points = g('min_points', 3)      # below-floor points per 10 cm cell
        self.height = g('publish_height', 0.2)
        self.period = 1.0 / g('max_rate', 5.0)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, '/camera/hazards', 5)
        self.create_subscription(PointCloud2, '/camera/cloud', self.on_cloud, qos_profile_sensor_data)
        self.last = 0.0
        self.last_log = 0.0
        self.get_logger().info(f'looking for pits deeper than {self.depth:.2f} m and low '
                               f'obstacles higher than {self.bump:.2f} m, up to '
                               f'{self.max_range:.1f} m ahead')

    def on_cloud(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < self.period:
            return
        self.last = now
        try:
            t = self.tf.lookup_transform(self.base, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                         timeout=Duration(seconds=0.1))
        except Exception:
            return
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(xyz) == 0:
            return
        R = quat_to_matrix(t.transform.rotation)
        cam = np.array([t.transform.translation.x, t.transform.translation.y,
                        t.transform.translation.z])
        p = xyz.astype(np.float64) @ R.T + cam
        holes, _ = find_pits(p, cam, depth=self.depth, max_range=self.max_range,
                             min_points=self.min_points, bump=self.bump or None)
        out = np.c_[holes, np.full(len(holes), self.height)].astype(np.float32)
        msg.header.frame_id = self.base
        self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, out.tolist()))
        if len(holes) and now - self.last_log > 3.0:
            self.last_log = now
            dist = np.hypot(holes[:, 0], holes[:, 1]).min()
            self.get_logger().info(f'pit / low obstacle seen {dist:.1f} m from the rover '
                                   f'({len(holes)} cells) - marked as obstacle')


def main():
    rclpy.init()
    n = PitDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
