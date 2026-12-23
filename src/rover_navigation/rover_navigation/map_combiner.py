"""
map_combiner: ONE map for Nav2 planning = arena walls map + the camera map (live or stored).

Nav2's global costmap takes its size from its map, so two separate map layers would keep resizing
it to whichever map arrived last (a small, growing camera map would cut off the arena). This node
merges the maps into one grid that covers ALL of them plus a margin, and only ever grows.

    inputs:  ['/map', '/vslam_map']   (arena walls + live camera map)   or  ['/map', '/stored_map']
    output:  /nav_map                 (transient local, frame 'map')
A cell is an obstacle if ANY map says obstacle, free if any says free and none says obstacle,
otherwise unknown.

KNOWN-ONLY mode (known_only: true, the default of real_nav / sim_nav, live or stored map): the
rover may only drive on floor the camera has SEEN. Everything not mapped becomes an obstacle, so the
planned path (blue line) stays on known floor. walls_only maps (the arena walls map, which is
"free" everywhere) add only their walls. Small unseen gaps inside the seen floor (fill_gaps) and
the ground the rover itself is standing on / has driven over (trail_radius) count as known.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def load_map_yaml(path):
    """map_server-style YAML + PGM (P5) -> OccupancyGrid (trinary: 0 free, 100 occupied, -1)."""
    import os
    import re
    import yaml
    with open(path) as f:
        y = yaml.safe_load(f)
    img = y['image'] if os.path.isabs(y['image']) else os.path.join(os.path.dirname(path), y['image'])
    with open(img, 'rb') as f:
        d = f.read()
    m = re.match(rb'P5\s+(?:#.*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', d)
    if not m:
        raise RuntimeError(f'{img}: only binary PGM (P5) maps are supported')
    w, h, mx = map(int, m.groups())
    v = np.frombuffer(d[m.end():m.end() + w * h], np.uint8).reshape(h, w).astype(np.float64)
    occ = v / mx if y.get('negate', 0) else (mx - v) / mx
    out = np.full((h, w), -1, np.int8)
    out[occ > float(y.get('occupied_thresh', 0.65))] = 100
    out[occ < float(y.get('free_thresh', 0.25))] = 0
    g = OccupancyGrid()
    g.header.frame_id = 'map'
    g.info.resolution = float(y['resolution'])
    g.info.width, g.info.height = w, h
    g.info.origin.position.x, g.info.origin.position.y = float(y['origin'][0]), float(y['origin'][1])
    g.info.origin.orientation.w = 1.0
    g.data = out[::-1].reshape(-1).tolist()          # PGM top row = map's last row
    return g


def disc(r):
    """(dy, dx) offsets of a disc of radius r cells."""
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r]


def dilate(mask, offsets):
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dy, dx in offsets:
        out[max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] |= \
            mask[max(0, -dy):h + min(0, -dy), max(0, -dx):w + min(0, -dx)]
    return out


def close_gaps(mask, r):
    """Fill holes / gaps narrower than ~2r cells (dilate, then erode)."""
    if r <= 0:
        return mask
    k = disc(r)
    return ~dilate(~dilate(mask, k), k)


class MapCombiner(Node):
    def __init__(self):
        super().__init__('map_combiner')
        self.declare_parameter('inputs', ['/map', '/vslam_map'])
        self.declare_parameter('output', '/nav_map')
        self.declare_parameter('margin', 3.0)          # m of free space around everything
        self.declare_parameter('max_rate', 1.0)        # Hz, at most this often
        self.declare_parameter('walls_only', [''])     # these inputs add only their obstacles
        self.declare_parameter('known_only', False)    # not mapped = obstacle
        self.declare_parameter('fill_gaps', 0.3)       # m, unseen gaps this narrow = known floor
        self.declare_parameter('trail_radius', 0.75)   # m around where the rover is / has been
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('stored_yaml', '')      # stored camera map file -> /stored_map
        self.declare_parameter('seen_output', '/seen_map')  # known_only: 0 seen, 100 obstacle,
                                                            # -1 not seen (planner's optimistic route)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.maps = {}
        for t in self.get_parameter('inputs').value:
            self.create_subscription(OccupancyGrid, t, lambda m, t=t: self.on_map(t, m), qos)
        self.pub = self.create_publisher(OccupancyGrid, self.get_parameter('output').value, qos)
        self.seen_pub = None
        self.margin = float(self.get_parameter('margin').value)
        self.walls_only = set(t for t in self.get_parameter('walls_only').value if t)
        self.known_only = bool(self.get_parameter('known_only').value)
        self.fill_gaps = float(self.get_parameter('fill_gaps').value)
        self.trail_r = float(self.get_parameter('trail_radius').value)
        self.base = self.get_parameter('base_frame').value
        self.trail = set()                             # 10 cm cells the rover has been on
        if self.known_only:
            if self.get_parameter('seen_output').value:
                self.seen_pub = self.create_publisher(
                    OccupancyGrid, self.get_parameter('seen_output').value, qos)
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.create_timer(0.2, self.track_rover)
            self.get_logger().info('KNOWN-ONLY: paths only on floor the camera has seen '
                                   '(not mapped = obstacle)')
        self.bounds = None                             # x0, y0, x1, y1 (only grows)
        self.res = None
        self.dirty = False
        stored = self.get_parameter('stored_yaml').value
        if stored:
            # load the stored map HERE (no separate map_server: its start-up handshake sometimes
            # got lost, leaving Nav2 with no stored map) and also publish it for the local costmap
            g = load_map_yaml(stored)
            g.header.stamp = self.get_clock().now().to_msg()
            self.stored_pub = self.create_publisher(OccupancyGrid, '/stored_map', qos)
            self.stored_pub.publish(g)
            self.maps['/stored_map'] = g
            self.dirty = True
            self.get_logger().info(f'stored map {stored}: {g.info.width} x {g.info.height} cells')
        self.create_timer(1.0 / float(self.get_parameter('max_rate').value), self.publish)

    def on_map(self, topic, msg):
        if msg.info.width == 0 or msg.info.height == 0:
            return
        self.maps[topic] = msg
        self.dirty = True

    def track_rover(self):
        try:
            t = self.tf.lookup_transform('map', self.base, Time())
        except Exception:
            return
        cell = (round(t.transform.translation.x / 0.1), round(t.transform.translation.y / 0.1))
        if cell not in self.trail:                     # a set: driving the same way every cycle
            self.trail.add(cell)                       # does not make it grow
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
        for topic, m in self.maps.items():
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
            if topic not in self.walls_only:
                free[cy[f], cx[f]] = True
        if self.known_only:
            free = close_gaps(free, int(round(self.fill_gaps / 2 / res)))
            if self.trail:
                tr = np.array(sorted(self.trail), np.float64) * 0.1
                ti = ((tr[:, 0] - bx0) / res).astype(int)
                tj = ((tr[:, 1] - by0) / res).astype(int)
                k = np.array(disc(int(round(self.trail_r / res))))
                jj = (tj[:, None] + k[None, :, 0]).ravel()
                ii = (ti[:, None] + k[None, :, 1]).ravel()
                ok = (ii >= 0) & (ii < w) & (jj >= 0) & (jj < h)
                free[jj[ok], ii[ok]] = True
            out = np.full((h, w), 100, np.int8)       # not mapped = obstacle
        else:
            out = np.full((h, w), -1, np.int8)
        out[free] = 0
        out[occ] = 100
        stamp = self.get_clock().now().to_msg()

        def grid(a):
            g = OccupancyGrid()
            g.header.frame_id = 'map'
            g.header.stamp = stamp
            g.info.resolution = res
            g.info.width, g.info.height = w, h
            g.info.origin.position.x, g.info.origin.position.y = bx0, by0
            g.info.origin.orientation.w = 1.0
            g.data = a.reshape(-1).tolist()
            return g
        if self.seen_pub is not None:                  # same grid, "not seen" kept apart from
            seen = np.full((h, w), -1, np.int8)        # obstacles (for the planner's route)
            seen[free] = 0
            seen[occ] = 100
            self.seen_pub.publish(grid(seen))
        self.pub.publish(grid(out))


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
