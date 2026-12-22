"""
map_combiner: ONE map for Nav2 planning = arena walls map + the camera map (live or stored).

Nav2's global costmap takes its size from its map, so two separate map layers would keep resizing
it to whichever map arrived last (a small, growing camera map would cut off the arena). This node
merges the maps into one grid that covers ALL of them plus a margin, and only ever grows.

    inputs:  ['/map', '/vslam_map']   (arena walls + live camera map)   or  ['/map', '/stored_map']
    output:  /nav_map                 (transient local, frame 'map')
A cell is an obstacle if ANY map says obstacle, free if any says free and none says obstacle,
otherwise unknown.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapCombiner(Node):
    def __init__(self):
        super().__init__('map_combiner')
        self.declare_parameter('inputs', ['/map', '/vslam_map'])
        self.declare_parameter('output', '/nav_map')
        self.declare_parameter('margin', 3.0)          # m of free space around everything
        self.declare_parameter('max_rate', 1.0)        # Hz, at most this often
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.maps = {}
        for t in self.get_parameter('inputs').value:
            self.create_subscription(OccupancyGrid, t, lambda m, t=t: self.on_map(t, m), qos)
        self.pub = self.create_publisher(OccupancyGrid, self.get_parameter('output').value, qos)
        self.margin = float(self.get_parameter('margin').value)
        self.bounds = None                             # x0, y0, x1, y1 (only grows)
        self.res = None
        self.dirty = False
        self.create_timer(1.0 / float(self.get_parameter('max_rate').value), self.publish)

    def on_map(self, topic, msg):
        if msg.info.width == 0 or msg.info.height == 0:
            return
        self.maps[topic] = msg
        self.dirty = True

    def publish(self):
        if not self.dirty or not self.maps:
            return
        self.dirty = False
        maps = list(self.maps.values())
        res = self.res or min(m.info.resolution for m in maps)
        self.res = res
        # bounds of all maps (+ margin); grow in whole margin steps so Nav2 resizes rarely
        x0 = min(m.info.origin.position.x for m in maps)
        y0 = min(m.info.origin.position.y for m in maps)
        x1 = max(m.info.origin.position.x + m.info.width * m.info.resolution for m in maps)
        y1 = max(m.info.origin.position.y + m.info.height * m.info.resolution for m in maps)
        b = self.bounds
        if b is None or x0 < b[0] or y0 < b[1] or x1 > b[2] or y1 > b[3]:
            m = self.margin
            nb = (x0 - m, y0 - m, x1 + m, y1 + m)
            if b is not None:
                nb = (min(nb[0], b[0]), min(nb[1], b[1]), max(nb[2], b[2]), max(nb[3], b[3]))
            self.bounds = nb
            self.get_logger().info(f'planning map {nb[2] - nb[0]:.1f} x {nb[3] - nb[1]:.1f} m')
        bx0, by0, bx1, by1 = self.bounds
        w, h = int(math.ceil((bx1 - bx0) / res)), int(math.ceil((by1 - by0) / res))
        occ = np.zeros((h, w), bool)
        free = np.zeros((h, w), bool)
        for m in maps:
            r = m.info.resolution
            d = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
            ys, xs = np.nonzero(d >= 0)
            if len(xs) == 0:
                continue
            # cell centres of this map -> combined grid indices
            cx = ((m.info.origin.position.x + (xs + 0.5) * r - bx0) / res).astype(int)
            cy = ((m.info.origin.position.y + (ys + 0.5) * r - by0) / res).astype(int)
            ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
            v = d[ys, xs]
            o = ok & (v >= 65)
            f = ok & (v < 65)
            occ[cy[o], cx[o]] = True
            free[cy[f], cx[f]] = True
        out = np.full((h, w), -1, np.int8)
        out[free] = 0
        out[occ] = 100
        g = OccupancyGrid()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = res
        g.info.width, g.info.height = w, h
        g.info.origin.position.x, g.info.origin.position.y = bx0, by0
        g.info.origin.orientation.w = 1.0
        g.data = out.reshape(-1).tolist()
        self.pub.publish(g)


def main():
    rclpy.init()
    n = MapCombiner()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
