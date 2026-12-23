"""
move: type how far the rover should go, press Enter - it drives there by itself.
Distance is measured by the CAMERA (ZED visual-inertial odometry + RTAB-Map, fused with the wheels).

    ros2 run rover_navigation move            (with real_nav.launch.py or sim_nav.launch.py running)

Commands (metres / degrees), then Enter:
    x 2          2 m along the X axis  (X = the direction the rover faced at the START = towards
                 the excavation zone in the arena)          x -1  = 1 m back along X
    y 1.5        1.5 m along the Y axis (Y = to the LEFT of the start direction)   y -1 = to the right
    x 2 y 1      both at once (diagonal)
    f 1          1 m forward, the way the rover is facing now
    t 90         turn 90 deg left on the spot (t -90 = right)
    home         back to the start point
    where        show the position
    q            quit
Ctrl+C while moving = stop now.

How: Nav2 plans a STRAIGHT-LINE path (around obstacles: straight segments; with stored_map only
on the mapped floor) and drives; the last few centimetres are a slow straight "fine approach"
so the rover stops within ~3 cm of the target.
The rover's position comes from the camera, so the distance is what the camera measured.
Arena: X 0-9 m, Y 0-5 m - targets outside the arena map are refused (Nav2 could not plan there).
"""
import math
import re
import signal
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

FINE_TOL = 0.03          # m, fine approach stops this close
CLEARANCE = 0.65         # m, rover centre this far from walls: it can still SPIN there
                         # (0.66 x 0.68 m rover: corners sweep a 0.48 m circle + margin)
ARRIVED_TOL = 0.10       # m, 'ARRIVED' only if this close
ATTEMPTS = 3             # Nav2 tries per move (like go_to_zone)
FINE_MAX = 0.6           # m, only do the fine approach if Nav2 stopped closer than this
FINE_SPEED = 0.10        # m/s
TURN_SPEED = 0.8         # rad/s (fast spins blur the camera)
TURN_TOL = math.radians(2.0)


HELP = '''Type a command and press Enter (Ctrl+C = stop while moving):
    x 2        2 m along X (X = direction the rover faced at the start)   x -1 = back along X
    y 1.5      1.5 m along Y (Y = to the left of the start direction)    y -1 = to the right
    x 2 y 1    both (diagonal)     f 1   1 m forward (current heading)
    t 90       turn 90 deg left (t -90 = right)
    home       back to the start point      where   position      q   quit'''


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Move(Node):
    def __init__(self):
        super().__init__('move')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map = None          # arena walls
        self.nav_map = None      # planning map (stored_map: walls + camera map, unmapped = blocked)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), qos)
        self.create_subscription(OccupancyGrid, '/nav_map', lambda m: setattr(self, 'nav_map', m), qos)
        self.goal_handle = None
        self.stop_flag = False

    # ---------------- position (from the camera, via TF map -> base_footprint) ----------------
    def pose(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time())
                return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
            except Exception:
                time.sleep(0.05)
        raise RuntimeError('no rover position (TF map -> base_footprint): is real_nav / sim_nav running?')

    def arena_xy(self, x, y):
        """map -> arena (world) coordinates, for printing."""
        try:
            t = self.tf.lookup_transform('world', 'map', Time())
            yw = yaw_of(t.transform.rotation)
            return (t.transform.translation.x + math.cos(yw) * x - math.sin(yw) * y,
                    t.transform.translation.y + math.sin(yw) * x + math.cos(yw) * y)
        except Exception:
            return None

    def where(self):
        x, y, yw = self.pose()
        a = self.arena_xy(x, y)
        arena = f'   (arena X {a[0]:.2f}  Y {a[1]:.2f})' if a else ''
        print(f'   position from start: x {x:+.2f} m  y {y:+.2f} m  heading {math.degrees(yw):+.0f} deg{arena}')

    def inside_map(self, x, y):
        """Planning map if there is one (stored_map: unmapped floor = blocked), else the walls."""
        m = self.nav_map or self.map
        if m is None:
            return True, ''
        known = m is self.nav_map
        i = int((x - m.info.origin.position.x) / m.info.resolution)
        j = int((y - m.info.origin.position.y) / m.info.resolution)
        if not (0 <= i < m.info.width and 0 <= j < m.info.height):
            return False, 'outside the map'
        if known and m.data[j * m.info.width + i] >= 65:
            return False, 'not on the KNOWN floor (not mapped by the camera, or an obstacle)'
        r = int(math.ceil(CLEARANCE / m.info.resolution))
        for jj in range(max(0, j - r), min(m.info.height, j + r + 1)):
            for ii in range(max(0, i - r), min(m.info.width, i + r + 1)):
                if (ii - i) ** 2 + (jj - j) ** 2 <= r * r and m.data[jj * m.info.width + ii] >= 65:
                    what = 'a wall / obstacle / the edge of the mapped floor' if known else 'a wall'
                    return False, f'too close to {what} (the rover needs {CLEARANCE:.2f} m)'
        return True, ''

    # ---------------- driving ----------------
    def send_twist(self, v, w):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.twist.linear.x, t.twist.angular.z = float(v), float(w)
        self.cmd.publish(t)

    def stop(self):
        for _ in range(3):
            self.send_twist(0.0, 0.0)
            time.sleep(0.05)

    def turn_to(self, target_yaw):
        t_end = time.monotonic() + 30.0
        while not self.stop_flag and time.monotonic() < t_end:
            err = wrap(target_yaw - self.pose()[2])
            if abs(err) < TURN_TOL:
                break
            w = max(0.25, min(TURN_SPEED, 1.5 * abs(err)))     # slow down near the end
            self.send_twist(0.0, math.copysign(w, err))
            time.sleep(0.05)
        self.stop()

    def nav_to(self, gx, gy, gyaw):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Nav2 is not running (no navigate_to_pose)')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        fut = self.nav.send_goal_async(goal)
        while not fut.done():
            time.sleep(0.05)
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            print('   Nav2 refused the goal')
            return False
        res = self.goal_handle.get_result_async()
        last = 0.0
        while not res.done():
            if self.stop_flag:
                return False
            if time.monotonic() - last > 3.0:
                last = time.monotonic()
                x, y, _ = self.pose()
                print(f'   ... {math.hypot(gx - x, gy - y):.2f} m to go')
            time.sleep(0.1)
        self.goal_handle = None
        st = res.result().status
        if st != 4:                               # 4 = SUCCEEDED
            print(f'   Nav2 gave up (status {st})')
        return st == 4

    def fine_approach(self, gx, gy):
        """Nav2 stops within ~0.3 m: drive the rest slowly and straight, measured by the camera."""
        x, y, yw = self.pose()
        d = math.hypot(gx - x, gy - y)
        if d <= FINE_TOL or d > FINE_MAX:
            return
        if abs(wrap(math.atan2(gy - y, gx - x) - yw)) > math.radians(10):
            self.turn_to(math.atan2(gy - y, gx - x))
        x0, y0, yw = self.pose()
        ux, uy = math.cos(yw), math.sin(yw)
        t_end = time.monotonic() + d / FINE_SPEED * 2 + 3
        while not self.stop_flag and time.monotonic() < t_end:
            x, y, _ = self.pose()
            ahead = (gx - x) * ux + (gy - y) * uy           # distance left along the heading
            if ahead <= FINE_TOL:
                break
            self.send_twist(min(FINE_SPEED, 0.05 + ahead), 0.0)
            time.sleep(0.05)
        self.stop()

    def go(self, dx, dy, relative_to_heading=False):
        x0, y0, yw0 = self.pose()
        if relative_to_heading:                     # 'f': along the current heading
            dx, dy = dx * math.cos(yw0), dx * math.sin(yw0)
        gx, gy = x0 + dx, y0 + dy
        dist = math.hypot(dx, dy)
        ok, why = self.inside_map(gx, gy)
        if not ok:
            a = self.arena_xy(gx, gy)
            at = f' (arena X {a[0]:.1f}, Y {a[1]:.1f})' if a else ''
            x0a = self.arena_xy(x0, y0)
            now = f' You are at arena X {x0a[0]:.1f}, Y {x0a[1]:.1f}.' if x0a else ''
            print(f'   NOT SENT: target is {why}{at}. Arena: X 0-9 m, Y 0-5 m.{now}')
            return
        heading = math.atan2(dy, dx) if dist > 0.05 else yw0
        print(f'   going {dist:.2f} m to x {gx:+.2f}  y {gy:+.2f} ...')
        t0 = time.monotonic()
        for attempt in range(1, ATTEMPTS + 1):            # a short camera hiccup can abort Nav2
            ok = self.nav_to(gx, gy, heading)
            if self.stop_flag:
                return
            x, y, _ = self.pose()
            if ok or math.hypot(gx - x, gy - y) <= ARRIVED_TOL:
                break
            if attempt < ATTEMPTS:
                print(f'   retrying ({attempt + 1}/{ATTEMPTS}) ...')
                time.sleep(1.0)
        else:
            print('   Nav2 could not reach it (blocked / no path). Rover stopped.')
        self.fine_approach(gx, gy)
        x1, y1, _ = self.pose()
        off = math.hypot(gx - x1, gy - y1)
        word = 'ARRIVED' if off <= ARRIVED_TOL else f'STOPPED {off:.2f} m SHORT'
        print(f'   {word}. Camera measured: moved {math.hypot(x1 - x0, y1 - y0):.2f} m '
              f'(asked {dist:.2f} m), off target by {off * 100:.0f} cm '
              f'in {time.monotonic() - t0:.0f} s')

    def turn(self, deg):
        _, _, yw = self.pose()
        target = wrap(yw + math.radians(deg))
        print(f'   turning {deg:+.0f} deg ...')
        self.turn_to(target)
        print(f'   DONE. heading now {math.degrees(self.pose()[2]):+.0f} deg '
              f'(off by {abs(math.degrees(wrap(target - self.pose()[2]))):.1f} deg)')

    def cancel(self):
        self.stop_flag = True
        if self.goal_handle is not None:
            f = self.goal_handle.cancel_goal_async()
            end = time.monotonic() + 3.0
            while not f.done() and time.monotonic() < end:
                time.sleep(0.05)
            self.goal_handle = None
        self.stop()


def parse(line):
    """'x 2 y -1' -> ('go', dx, dy); 'f 1' -> ('fwd', 1); 't 90' -> ('turn', 90)."""
    # words and numbers; units like '10m', '2 meters', '90deg' are allowed and ignored
    w = [t for t in re.findall(r'[a-z]+|[-+]?\d*\.?\d+', line.lower())
         if t not in ('m', 'meter', 'meters', 'metre', 'metres', 'deg', 'degree', 'degrees')]
    if not w:
        return None
    if w[0] in ('q', 'quit', 'exit'):
        return ('quit',)
    if w[0] in ('where', 'w', 'pos'):
        return ('where',)
    if w[0] in ('home', 'start'):
        return ('home',)
    vals = {}
    i = 0
    while i < len(w):
        key = w[i]
        if i + 1 >= len(w):
            raise ValueError(f"'{key}' needs a number")
        vals[key] = float(w[i + 1])
        i += 2
    if set(vals) <= {'x', 'y'}:
        return ('go', vals.get('x', 0.0), vals.get('y', 0.0))
    if set(vals) == {'f'}:
        return ('fwd', vals['f'])
    if set(vals) == {'t'}:
        return ('turn', vals['t'])
    raise ValueError('use: x <m>, y <m>, x <m> y <m>, f <m>, t <deg>, home, where, q')


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    n = Move()
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    # simulation? (a /clock publisher exists) -> use simulation time for TF
    time.sleep(1.0)
    if n.count_publishers('/clock') > 0:
        n.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        time.sleep(1.0)

    def on_sigint(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sigint)

    print(HELP)
    try:
        n.where()
    except RuntimeError as e:
        print(e)
    while True:
        try:
            line = input('\nmove> ')
        except (EOFError, KeyboardInterrupt):
            break
        try:
            cmd = parse(line)
            if cmd is None:
                continue
            if cmd[0] == 'quit':
                break
            n.stop_flag = False
            if cmd[0] == 'where':
                n.where()
            elif cmd[0] == 'home':
                x, y, _ = n.pose()
                n.go(-x, -y)
            elif cmd[0] == 'go':
                n.go(cmd[1], cmd[2])
            elif cmd[0] == 'fwd':
                n.go(cmd[1], 0.0, relative_to_heading=True)
            elif cmd[0] == 'turn':
                n.turn(cmd[1])
        except KeyboardInterrupt:
            n.cancel()
            print('\n   STOPPED by you (Ctrl+C). Type q to quit.')
        except (ValueError, RuntimeError) as e:
            print(f'   {e}')
    n.cancel()
    ex.shutdown()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
