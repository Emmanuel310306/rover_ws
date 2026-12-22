"""
live_map_saver: STORES THE CAMERA MAP WHILE THE ROVER RUNS (started by real_nav / sim_nav).

Every `period` seconds (and when the launch is stopped) it writes the map RTAB-Map is building:
    <out_dir>/<name>.pgm + <name>.yaml    2-D map seen from above (white free, black obstacle)
    <out_dir>/<name>_cloud.ply             coloured 3-D point cloud
next to RTAB-Map's own database <out_dir>/<name>.db (written by RTAB-Map itself).
So a run is stored even if the laptop is switched off without Ctrl+C (up to `period` s lost).

Navigate on a stored run later:
    ros2 launch rover_navigation real_nav.launch.py stored_map:=last            (newest run)
    ros2 launch rover_navigation real_nav.launch.py stored_map:=~/rover_maps/runs/run_<date>
"""
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


def write_atomic(path, data, mode='wb'):
    tmp = path + '.tmp'
    with open(tmp, mode) as f:
        f.write(data)
    os.replace(tmp, path)


class LiveMapSaver(Node):
    def __init__(self):
        super().__init__('live_map_saver')
        self.declare_parameter('out_dir', os.path.expanduser('~/rover_maps/runs/live'))
        self.declare_parameter('name', 'map')
        self.declare_parameter('period', 30.0)
        self.out = os.path.expanduser(self.get_parameter('out_dir').value)
        self.name = self.get_parameter('name').value
        os.makedirs(self.out, exist_ok=True)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.grid = self.cloud = None
        self.saved_grid = self.saved_cloud = None
        self.create_subscription(OccupancyGrid, '/vslam_map', self.on_grid, qos)
        self.create_subscription(PointCloud2, '/cloud_map', self.on_cloud, qos)
        self.create_timer(float(self.get_parameter('period').value), self.save)
        self.get_logger().info(f'storing the live camera map in {self.out}/ every '
                               f'{self.get_parameter("period").value:.0f} s')

    def on_grid(self, msg):
        self.grid = msg

    def on_cloud(self, msg):
        self.cloud = msg

    # ---- 2-D map: same format as nav2 map_saver (trinary pgm + yaml) ----
    def save_grid(self, g):
        w, h = g.info.width, g.info.height
        d = np.array(g.data, dtype=np.int16).reshape(h, w)
        img = np.full((h, w), 205, np.uint8)            # unknown = grey
        img[(d >= 0) & (d <= 25)] = 254                 # free = white
        img[d >= 65] = 0                                # occupied = black
        img = np.flipud(img)                            # pgm row 0 = top
        write_atomic(os.path.join(self.out, self.name + '.pgm'),
                     f'P5\n{w} {h}\n255\n'.encode() + img.tobytes())
        o = g.info.origin.position
        write_atomic(os.path.join(self.out, self.name + '.yaml'),
                     f'image: {self.name}.pgm\nresolution: {g.info.resolution}\n'
                     f'origin: [{o.x}, {o.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
                     f'free_thresh: 0.196\nmode: trinary\n', 'w')

    # ---- 3-D map: binary PLY with colour ----
    def save_cloud(self, c):
        f = {x.name: x.offset for x in c.fields}
        if not all(k in f for k in ('x', 'y', 'z')):
            return
        n = c.width * c.height
        raw = np.frombuffer(bytes(c.data), np.uint8).reshape(n, c.point_step)
        xyz = np.stack([raw[:, f[k]:f[k] + 4].copy().view(np.float32)[:, 0]
                        for k in ('x', 'y', 'z')], 1)
        ok = np.isfinite(xyz).all(1)
        if 'rgb' in f:
            rgb = raw[:, f['rgb']:f['rgb'] + 4]          # float32 packed: b g r x (little endian)
            col = np.stack([rgb[:, 2], rgb[:, 1], rgb[:, 0]], 1)
        else:
            col = np.full((n, 3), 200, np.uint8)
        xyz, col = xyz[ok], col[ok]
        rec = np.zeros(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                         ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
        rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        rec['r'], rec['g'], rec['b'] = col[:, 0], col[:, 1], col[:, 2]
        head = ('ply\nformat binary_little_endian 1.0\n'
                f'element vertex {len(rec)}\nproperty float x\nproperty float y\nproperty float z\n'
                'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
        write_atomic(os.path.join(self.out, self.name + '_cloud.ply'), head.encode() + rec.tobytes())

    def save(self):
        try:
            if self.grid is not None and self.grid is not self.saved_grid:
                self.save_grid(self.grid)
                self.saved_grid = self.grid
            if self.cloud is not None and self.cloud is not self.saved_cloud:
                self.save_cloud(self.cloud)
                self.saved_cloud = self.cloud
                self.get_logger().info(
                    f'map stored ({self.cloud.width * self.cloud.height} 3-D points)',
                    throttle_duration_sec=120.0)
        except Exception as e:  # never stop the run because of a file problem
            self.get_logger().warn(f'could not store the map: {e}')


def main():
    rclpy.init()
    n = LiveMapSaver()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.save()                    # last save on Ctrl+C
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
