"""
mission: the AUTONOMOUS run. The rover drives a list of points in a loop until YOU stop it,
going straight on from each point to the next (no stop at the points).

    ros2 launch rover_navigation real_nav.launch.py mission:=true   # ONE command: starts it too
    ros2 run rover_navigation mission                       # runs until Ctrl+C
    ros2 run rover_navigation mission --ros-args -p waypoints:=zones   # built-in zone loop
    ros2 run rover_navigation mission --ros-args -p run_time:=600.0
    ros2 run rover_navigation mission --ros-args -p actuator:=true     # WITH dig / dump
    ros2 run rover_navigation mission --ros-args -p zone_wait:=10.0    # stop 10 s at each point

YOUR POINTS (default, waypoints:=click): the mission waits until you set the points in RViz,
Navigation 2 panel (left side):
    1. click "Waypoint / Nav Through Poses Mode"
    2. click "Nav2 Goal" (top bar), then click on the map = point 1 (real rover: only the point
       counts, it does not turn to the arrow's direction). "Nav2 Goal" again for point 2, 3, ...
    3. click "Start Waypoint Following"      (NOT "Start Nav Through Poses")
    -> point 1 -> point 2 -> ... -> last point -> point 1 -> ... until Ctrl+C.
       "Cancel" in the panel = the rover stops, the mission waits for new points.
       New points (steps 1-3 again) replace the old ones at any time.
       The panel's "Num of loops" is not needed: the list always repeats.
    Points closer than wall_clearance (0.9 m) to the arena walls are moved inwards (the walls are
    transparent - the camera does not see them, and the rover needs room to turn).
BUILT-IN ZONES (waypoints:=zones): start -> excavation -> construction -> excavation -> ...
    (arena coordinates from go_to_zone.ZONES). Points from RViz still replace them.
ONE plain "Nav2 Goal" click (not in waypoint mode) while the mission drives: the rover goes there
first, the mission waits for it, then continues its list.

STOP: press Ctrl+C in this terminal -> the current drive is cancelled (rover stops), the actuator
gets "stop", and the summary is printed. (run_time > 0 adds an automatic time limit.)

ACTUATOR IS SKIPPED by default (actuator:=false): the rover only drives.
With -p actuator:=true: at the start the actuator is HOMED (fully retracted, ~52 s) - the Arduino
can only estimate the actuator position by time. At the points it then DIGS (extends) and DUMPS
(retracts) in turn: zones = dig at excavation, dump at construction; your points = dig at
point 1, dump at point 2, dig at the next, ...

Paths: straight lines, only on floor the camera has seen (the path grows while driving).

Time limit (only if run_time > 0): a new round only starts if the time left is enough for a
whole round (average so far, or `first_cycle_estimate`) - a load dug but never dumped scores nothing.

Actuator: publishes "home" / "extend" / "retract" / "stop" on /actuator/command (std_msgs/String)
and waits until /actuator/state says "stopped" at the end (/actuator/position 1.0 or 0.0), from
rover_base (real rover). No actuator feedback (simulation) -> it just waits dig_time / dump_time.

RViz: "Mission points" shows the list (numbered, the one it drives to now in yellow).
Output (terminal): every step with the clock, and a summary at the end.
"""
import math
import signal
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import BackUp, FollowWaypoints, NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_action_status_default
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, Float32, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from rover_navigation.go_to_zone import ZONES

ARENA = (9.0, 5.0)                    # m, inner size (x towards excavation, y)
RUNNING = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
HOW_TO = """   In RViz, Navigation 2 panel (left side):
     1. click "Waypoint / Nav Through Poses Mode"
     2. click "Nav2 Goal" (top bar), then click on the map = point 1
        (only the point counts, not the arrow's direction). "Nav2 Goal" again for point 2, 3, ...
     3. click "Start Waypoint Following"   (NOT "Start Nav Through Poses")
   The rover then drives 1 -> 2 -> ... -> last -> 1 -> ... until Ctrl+C{w}.
   "Cancel" in the panel = rover stops, then set new points the same way."""


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rgba(r, g, b, a):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        p = self.declare_parameter
        p('waypoints', 'click')           # click = YOUR points from RViz; zones = built-in loop
        p('run_time', 0.0)                # s, 0 = no limit: run until Ctrl+C
        p('dig_time', 52.0)               # s, actuator fully extends (50 s + end push), timed
        p('dump_time', 52.0)              # s, actuator fully retracts                   wait
        p('actuator', False)              # False = skip dig / dump (drive only)
        p('home_at_start', True)          # retract the actuator fully at the start
        p('first_cycle_estimate', 300.0)  # s, used until one round has been timed
        p('goal_attempts', 3)             # tries per drive (keep_trying: false)
        p('keep_trying', True)            # never give up on a point: retry until Ctrl+C / time up
        p('ready_timeout', 300.0)         # s to wait for Nav2 + rover position at the start
        p('zone_wait', 0.0)               # s the rover stays at each point (0 = drives on)
        p('stall_time', 45.0)             # s without getting closer -> look around / retry
        p('wall_clearance', 0.9)          # m: goals at least this far from the arena walls
        p('back_out', True)               # wedged (can't turn): reverse 30 cm along the way in
        p('arrive_tolerance', 0.45)       # m from the point = arrived
        p('zone_radius', 0.8)             # m: point blocked (rock) -> this close is good enough
        g = lambda n: self.get_parameter(n).value
        self.mode = str(g('waypoints')).strip().lower()
        self.run_time, self.dig_time, self.dump_time = g('run_time'), g('dig_time'), g('dump_time')
        self.first_estimate, self.attempts = g('first_cycle_estimate'), g('goal_attempts')
        self.keep_trying, self.ready_timeout = g('keep_trying'), g('ready_timeout')
        self.arrive_tol, self.zone_radius = g('arrive_tolerance'), g('zone_radius')
        self.zone_wait, self.stall_time = g('zone_wait'), g('stall_time')
        self.wall_clear, self.use_back_out = g('wall_clearance'), g('back_out')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.backup = ActionClient(self, BackUp, 'backup')
        self.act = self.create_publisher(String, '/actuator/command', 10)
        self.use_act = g('actuator')
        self.home = g('home_at_start') and self.use_act
        self.act_pos, self.act_state, self.act_seen = None, None, 0.0
        self.loaded = False               # actuator dug (extended), not dumped yet
        self.create_subscription(Float32, '/actuator/position', self.on_act_pos, 10)
        self.create_subscription(String, '/actuator/state', self.on_act_state, 10)
        self.t0 = None
        self.active = None                # current Nav2 goal handle (cancelled on Ctrl+C)
        self.cycles, self.times = 0, []

        # the point list. YOUR points come from the RViz Navigation 2 panel ("Start Waypoint
        # Following" sends them as a FollowWaypoints goal - this node is that server; Nav2's own
        # waypoint_follower is not started). The goal stays open while the list runs.
        self.points, self.start_index = [], 0
        self.pending, self.list_handle, self.done = None, None, {}
        self.wp_server = ActionServer(
            self, FollowWaypoints, 'follow_waypoints', execute_callback=self.wp_execute,
            goal_callback=self.wp_goal, handle_accepted_callback=self.wp_accepted,
            cancel_callback=lambda handle: CancelResponse.ACCEPT)
        # Nav2 goals that are NOT the mission's (one plain "Nav2 Goal" click, go_to_zone)
        self.my_ids, self.nav_status = set(), []
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self.on_nav_status, qos_profile_action_status_default)
        self.marks = self.create_publisher(
            MarkerArray, '/mission/points',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ---------------- helpers ----------------
    def clock(self):
        return 0.0 if self.t0 is None else time.monotonic() - self.t0

    def left(self):
        if self.run_time <= 0:
            return float('inf')
        return self.run_time - self.clock()

    def say(self, text):
        m, s = divmod(int(self.clock()), 60)
        print(f'[{m:02d}:{s:02d}] {text}', flush=True)

    def wait(self, seconds):
        """Wait (ROS keeps running). Ends early when new points / Cancel come from RViz."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end and not self.interrupted():
            rclpy.spin_once(self, timeout_sec=0.1)

    def tf_xy(self, target, source):
        end = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tf.can_transform(target, source, Time()):
                return self.tf.lookup_transform(target, source, Time()).transform
        raise RuntimeError(f'no TF {target} <- {source} (is navigation running?)')

    def to_frame(self, target, source, x, y):
        """(x, y) in frame `source` -> (x, y) in frame `target`, + the yaw between the frames."""
        t = self.tf_xy(target, source)
        a = yaw_of(t.rotation)
        return (t.translation.x + math.cos(a) * x - math.sin(a) * y,
                t.translation.y + math.sin(a) * x + math.cos(a) * y, a)

    def wait_ready(self):
        """Started together with real_nav / sim_nav: wait until Nav2 and the rover position are up."""
        t_end = time.monotonic() + self.ready_timeout
        last = 0.0
        while rclpy.ok():
            ok_nav = self.nav.wait_for_server(timeout_sec=1.0)
            ok_tf = self.tf.can_transform('map', 'base_footprint', Time()) and \
                self.tf.can_transform('map', 'world', Time())
            if ok_nav and ok_tf:
                return
            if time.monotonic() > t_end:
                raise RuntimeError('Nav2 / rover position not ready after '
                                   f'{self.ready_timeout:.0f} s (camera? Arduino?)')
            if time.monotonic() - last > 15.0:
                last = time.monotonic()
                print('[mission] waiting for ' + ', '.join(
                    w for w, ok in (('Nav2', ok_nav), ('rover position (TF)', ok_tf)) if not ok),
                    flush=True)
            rclpy.spin_once(self, timeout_sec=0.2)

    # ---------------- the point list (zones / YOUR points from RViz) ----------------
    def wp_goal(self, goal):
        if not goal.poses:
            self.say('RViz sent an EMPTY point list - click points with "Nav2 Goal" first')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def wp_accepted(self, handle):
        self.done[bytes(handle.goal_id.uuid)] = Future()
        if self.pending is not None:                       # an earlier list, not started yet
            self.finish(self.pending, 'replaced')
        self.pending = handle
        handle.execute()

    async def wp_execute(self, handle):
        """Runs while the list runs: waits until the mission ends it (finish())."""
        key = bytes(handle.goal_id.uuid)
        fut = self.done.get(key)
        how = 'stopped' if fut is None else await fut
        self.done.pop(key, None)
        res = FollowWaypoints.Result()
        if how == 'canceled' and handle.is_cancel_requested:
            handle.canceled()
        elif how == 'done':
            handle.succeed()
        else:
            res.error_code = FollowWaypoints.Result.UNKNOWN
            res.error_msg = {'replaced': 'replaced by new points',
                             'stopped': 'mission stopped'}.get(how, how)
            handle.abort()
        return res

    def finish(self, handle, how):
        fut = self.done.get(bytes(handle.goal_id.uuid))
        if fut is not None and not fut.done():
            fut.set_result(how)

    def interrupted(self):
        """New points from RViz, or "Cancel" pressed in the panel."""
        return self.pending is not None or (
            self.list_handle is not None and self.list_handle.is_cancel_requested)

    def clamp(self, x, y):
        """Arena metres: keep a goal wall_clearance away from the (transparent) walls."""
        c = self.wall_clear
        return min(max(x, c), ARENA[0] - c), min(max(y, c), ARENA[1] - c)

    def zone_points(self):
        pts = []
        for zone, act in (('excavation', 'extend'), ('construction', 'retract')):
            x, y = self.clamp(*ZONES[zone])
            pts.append({'name': zone.upper(), 'tag': zone.capitalize(), 'x': x, 'y': y,
                        'yaw': None, 'act': act})
        return pts

    def clicked_points(self, handle):
        """The poses from RViz -> arena metres (world frame), off the walls."""
        pts = []
        for i, ps in enumerate(handle.request.poses, 1):
            frame = ps.header.frame_id.lstrip('/') or 'map'
            wx, wy, a = self.to_frame('world', frame, ps.pose.position.x, ps.pose.position.y)
            cx, cy = self.clamp(wx, wy)
            moved = math.hypot(cx - wx, cy - wy)
            if moved > 0.05:
                self.say(f'   point {i} is too close to the arena wall - moved {moved:.2f} m '
                         f'inwards (the rover needs {self.wall_clear:.1f} m to turn)')
            pts.append({'name': f'POINT {i}', 'tag': str(i), 'x': cx, 'y': cy,
                        'yaw': yaw_of(ps.pose.orientation) + a, 'act': None})
        return pts

    def take_new_list(self):
        """New points from RViz replace the list; Cancel empties it. True if it changed."""
        changed = False
        if self.list_handle is not None and self.list_handle.is_cancel_requested:
            self.finish(self.list_handle, 'canceled')
            self.list_handle, self.points = None, []
            self.say('CANCEL pressed in RViz - rover stopped. Waiting for new points')
            changed = True
        if self.pending is not None:
            h, self.pending = self.pending, None
            changed = True
            if h.is_cancel_requested:
                self.finish(h, 'canceled')
                return changed
            try:
                pts = self.clicked_points(h)
            except RuntimeError as e:
                self.say(f'could not use the points from RViz ({e})')
                self.finish(h, 'no rover position (TF)')
                return changed
            if self.list_handle is not None:
                self.finish(self.list_handle, 'replaced')
            self.list_handle, self.points = h, pts
            self.start_index = min(h.request.goal_index, len(pts) - 1)
            self.say(f'NEW POINTS from RViz ({len(pts)}), arena metres: ' + '  '.join(
                f'{p["tag"]}: ({p["x"]:.1f}, {p["y"]:.1f})' for p in pts))
            self.say('   ' + ('drives there, then waits for new points' if len(pts) == 1 else
                              f'loop {" -> ".join(p["tag"] for p in pts)} -> {pts[0]["tag"]} '
                              f'-> ...{self.wait_text(" (", ")")} until Ctrl+C / Cancel'))
        return changed

    def wait_text(self, before='', after=''):
        """' (10 s at each point)' when the rover stops at the points, else ''."""
        if self.zone_wait <= 0:
            return ''
        return f'{before}{self.zone_wait:.0f} s at each point{after}'

    def feedback(self, i):
        if self.list_handle is not None:
            fb = FollowWaypoints.Feedback()
            fb.current_waypoint = i
            self.list_handle.publish_feedback(fb)

    def show_points(self, current=None):
        """RViz "Mission points": the list, numbered; the point it drives to now is yellow."""
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        route = Marker()
        route.header.frame_id, route.ns, route.id, route.type = 'world', 'route', 0, \
            Marker.LINE_STRIP
        route.pose.orientation.w, route.scale.x = 1.0, 0.03
        route.color = rgba(0.2, 0.7, 1.0, 0.8)
        for i, p in enumerate(self.points):
            on = i == current
            disc = Marker()
            disc.header.frame_id, disc.ns, disc.id, disc.type = 'world', 'points', i, \
                Marker.CYLINDER
            disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = p['x'], p['y'], 0.02
            disc.pose.orientation.w = 1.0
            disc.scale.x = disc.scale.y = 2 * self.arrive_tol
            disc.scale.z = 0.04
            disc.color = rgba(1.0, 0.85, 0.0, 0.85) if on else rgba(0.2, 0.7, 1.0, 0.55)
            text = Marker()
            text.header.frame_id, text.ns, text.id, text.type = 'world', 'labels', i, \
                Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = p['x'], p['y'], 0.5
            text.pose.orientation.w, text.scale.z, text.text = 1.0, 0.35, p['tag']
            text.color = rgba(1.0, 1.0, 1.0, 1.0)
            arr.markers += [disc, text]
            route.points.append(Point(x=p['x'], y=p['y'], z=0.03))
        if len(self.points) > 1:
            route.points.append(route.points[0])
            arr.markers.append(route)
        self.marks.publish(arr)

    # ---------------- driving ----------------
    def on_nav_status(self, msg):
        self.nav_status = msg.status_list

    def foreign_active(self):
        """A Nav2 goal that is not the mission's is running (one "Nav2 Goal" click, go_to_zone)."""
        return any(s.status in RUNNING and bytes(s.goal_info.goal_id.uuid) not in self.my_ids
                   for s in self.nav_status)

    def wait_manual(self):
        """YOUR own Nav2 Goal is running: let the rover get there first. True if it waited."""
        if not self.foreign_active():
            return False
        self.say('   your own Nav2 Goal (RViz click) is running - the mission waits until it ends')
        while rclpy.ok() and self.foreign_active() and not self.interrupted() and self.left() > 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.say('   your Nav2 Goal ended - the mission continues')
        return True

    def navigate(self, x, y, yaw):
        """One Nav2 goal (map frame). Returns the result status (4 = SUCCEEDED), None = rejected,
        'time' = run time over (drive cancelled), 'stall' = no progress for stall_time,
        'manual' = your own Nav2 Goal came in between (the mission waited for it),
        'changed' = new points / Cancel from RViz (drive cancelled)."""
        if self.wait_manual():
            return 'changed' if self.interrupted() else 'manual'
        if self.interrupted():
            return 'changed'
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        if not self.nav.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('Nav2 is not running (no navigate_to_pose server)')
        send = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            return None
        self.my_ids.add(bytes(handle.goal_id.uuid))
        self.active = handle
        res = handle.get_result_async()
        best, t_best, t_check = float('inf'), time.monotonic(), 0.0
        while rclpy.ok() and not res.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.interrupted():                         # new points / Cancel in RViz
                self.cancel(handle)
                return 'changed'
            if self.left() <= 0:                           # time is up: stop the rover
                self.say('   TIME UP - cancelling the drive, rover stops')
                self.cancel(handle)
                return 'time'
            if time.monotonic() - t_check > 1.0:           # getting closer to the goal?
                t_check = time.monotonic()
                rx, ry, _ = self.rover()
                d = math.hypot(x - rx, y - ry)
                if d < best - 0.2:
                    best, t_best = d, time.monotonic()
                elif time.monotonic() - t_best > self.stall_time:
                    self.cancel(handle)                    # e.g. waiting at the edge of the
                    return 'stall'                         # seen floor, nothing new in view
        self.active = None
        status = res.result().status
        if status == GoalStatus.STATUS_ABORTED:            # replaced by YOUR Nav2 Goal?
            end = time.monotonic() + 0.5
            while time.monotonic() < end and not self.foreign_active():
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.wait_manual():
                return 'changed' if self.interrupted() else 'manual'
        return status

    def cancel_quietly(self):
        if self.active is not None:
            self.cancel(self.active)

    def cancel(self, handle):
        fut = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.active = None

    def back_out(self, dist=0.3):
        """Wedged next to a wall / rock (too close to turn): reverse slowly along the way the rover
        came in (floor it has just driven over; Nav2's BackUp also checks the costmap)."""
        if not self.backup.wait_for_server(timeout_sec=2.0):
            return
        goal = BackUp.Goal()
        goal.target.x, goal.speed = float(dist), 0.08
        goal.time_allowance.sec = 12
        send = self.backup.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=5.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            return
        self.active = handle
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=20.0)
        self.active = None

    def rover(self):
        r = self.tf_xy('map', 'base_footprint')
        return r.translation.x, r.translation.y, yaw_of(r.rotation)

    def drive(self, p):
        """Drive to a point (arena metres). Returns True when arrived, False = run time over,
        'changed' = new points / Cancel from RViz. keep_trying: a failed drive is retried (after
        a short pause) until it arrives.

        Known floor only (default): while the point is on floor the camera has not seen yet, Nav2's
        path ends at the EDGE of the seen floor, facing the point; the path grows as the camera
        sees more. If Nav2 stops at such an edge ("succeeded" but not at the point), the drive is
        simply continued; no progress -> the rover looks left / right to see more floor."""
        name, gx, gy = p['name'], p['x'], p['y']          # already off the walls (clamp)
        attempt, best, stuck, edge_note, wedged = 0, float('inf'), 0, 0.0, 0
        while attempt < self.attempts or self.keep_trying:
            if self.interrupted():
                return 'changed'
            if self.left() <= 0:
                return False
            mx, my, wyaw = self.to_frame('map', 'world', gx, gy)
            rx, ry, _ = self.rover()
            yaw = math.atan2(my - ry, mx - rx) if p['yaw'] is None else p['yaw'] + wyaw
            status = self.navigate(mx, my, yaw)
            if status == 'time':
                return False
            if status == 'changed':
                return 'changed'
            if status == 'manual':                         # the rover went somewhere else
                best, stuck, wedged = float('inf'), 0, 0
                continue
            nx, ny, _ = self.rover()
            moved = math.hypot(nx - rx, ny - ry) > 0.1
            if status in (4, 'stall'):                     # SUCCEEDED / no progress for a while
                rx, ry, ryaw = self.rover()
                dist = math.hypot(mx - rx, my - ry)
                if dist <= self.arrive_tol:                # there (Nav2 may still be doing
                    if status == 'stall':                  # its last small turn)
                        self.cancel_quietly()
                    return True
                if status == 4 and dist < best - 0.2:
                    best, stuck = dist, 0
                else:
                    best = min(best, dist)
                    stuck = max(stuck + 1, 2) if status == 'stall' else stuck + 1
                if dist <= self.zone_radius and stuck >= 2:
                    self.say(f'   {name} is blocked - stopping {dist:.2f} m from it')
                    return True
                if stuck == 0:
                    if time.monotonic() - edge_note > 10.0:
                        edge_note = time.monotonic()
                        self.say(f'   at the edge of the seen floor, {dist:.1f} m from {name}: '
                                 'looking further')
                    self.wait(1.0)                         # let the camera map catch up
                elif stuck in (2, 3):                      # look left, then right: more floor
                    turn = math.pi / 2 if stuck == 2 else -math.pi / 2
                    self.say(f'   no seen floor closer to {name} ({dist:.1f} m) - turning '
                             f'{"left" if turn > 0 else "right"} to look')
                    self.navigate(rx, ry, ryaw + turn)
                    self.wait(1.5)
                elif stuck >= 4:
                    attempt += 1
                    of = '' if self.keep_trying else f'/{self.attempts}'
                    self.say(f'   no way to {name} found on the seen floor (attempt {attempt}{of})'
                             ' - waiting, then trying again')
                    stuck = 1
                    self.wait(5.0)
                else:
                    self.wait(2.0)
                continue
            attempt += 1
            of = '' if self.keep_trying else f'/{self.attempts}'
            self.say(f'   could not reach {name} (attempt {attempt}{of}' +
                     (', goal rejected' if status is None else '') + '), retrying')
            wedged = 0 if moved else wedged + 1
            if wedged == 2 and self.use_back_out:         # failing on the spot: too close to
                self.say('   rover does not move (too close to a wall / rock to turn?) - backing '
                         'up 30 cm the way it came')
                self.back_out()
            elif wedged >= 4 and wedged % 4 == 0:
                self.say('   ROVER STUCK: it does not move (too close to a wall / rock, or its '
                         'position on the map is wrong - check RViz). It keeps trying; move it '
                         'by hand if needed')
            self.wait(3.0)
        return False

    # ---------------- actuator ----------------
    def on_act_pos(self, msg):
        self.act_pos, self.act_seen = msg.data, time.monotonic()

    def on_act_state(self, msg):
        self.act_state, self.act_seen = msg.data, time.monotonic()

    def has_feedback(self):
        return time.monotonic() - self.act_seen < 1.5

    def wait_actuator_idle(self, timeout):
        """Wait until the actuator stops (feedback) - e.g. the homing still running."""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end and self.has_feedback() \
                and self.act_state != 'stopped':
            rclpy.spin_once(self, timeout_sec=0.1)

    def at_point(self, p):
        """At the point: the actuator digs / dumps (if it is on), and the rover stays zone_wait
        seconds in all (default 0: it drives on at once, or as soon as the actuator is done)."""
        t0 = time.monotonic()
        self.say(f'   ARRIVED at {p["name"]}' +
                 (f' - waiting {self.zone_wait:.0f} s' if self.zone_wait > 0 else ''))
        if self.use_act:
            cmd = p['act'] or ('retract' if self.loaded else 'extend')
            dig = cmd == 'extend'
            self.loaded = dig
            self.actuator(cmd, self.dig_time if dig else self.dump_time,
                          '   DIG' if dig else '   DUMP')
        rest = self.zone_wait - (time.monotonic() - t0)
        if rest > 0:
            self.wait(rest)

    def actuator(self, command, seconds, label):
        if not self.use_act:
            self.say(f'{label}: (actuator skipped)')
            return
        self.wait(0.3)                                    # collect fresh feedback
        if self.has_feedback() and self.act_state != 'stopped':
            self.say(f'{label}: waiting for the actuator (homing) to finish')
            self.wait_actuator_idle(seconds + 10.0)
        self.act.publish(String(data=command))
        if not self.has_feedback():                       # simulation / no Arduino feedback
            self.say(f'{label}: actuator {command.upper()} ({seconds:.0f} s, timed)')
            self.wait(seconds)
            return
        self.say(f'{label}: actuator {command.upper()} ...')
        t0, last = time.monotonic(), 0.0
        moved = False
        while rclpy.ok() and time.monotonic() - t0 < seconds + 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.interrupted():
                self.act.publish(String(data='stop'))
                self.say(f'{label}: actuator stopped (new points / Cancel from RViz)')
                return
            moved = moved or self.act_state in ('extending', 'retracting')
            if (moved or time.monotonic() - t0 > 2.0) and self.act_state == 'stopped':
                break
            if time.monotonic() - last >= 5.0 and self.act_pos is not None:
                last = time.monotonic()
                self.say(f'{label}:    actuator {self.act_pos * 100:.0f} %')
        else:
            self.say(f'{label}: actuator did not report "stopped" in time - continuing')
        pos = f'{self.act_pos * 100:.0f} %' if self.act_pos is not None else '?'
        self.say(f'{label}: actuator done ({pos}, {time.monotonic() - t0:.0f} s)')

    # ---------------- the mission ----------------
    def stop_rover(self):
        """Ctrl+C: cancel the running drive (Nav2 stops the wheels) and stop the actuator."""
        if self.active is not None:
            fut = self.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            self.active = None
        self.act.publish(String(data='stop'))
        self.end_lists()
        self.say('STOPPED by you (Ctrl+C): drive cancelled, rover stopped')

    def end_lists(self):
        """Tell RViz the point list has ended (the panel shows it as finished)."""
        for h in (self.list_handle, self.pending):
            if h is not None:
                self.finish(h, 'stopped')
        self.list_handle = self.pending = None
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        limit = 'until you press Ctrl+C' if self.run_time <= 0 else f'{self.run_time / 60:.1f} min'
        try:
            self.wait_ready()
        except KeyboardInterrupt:
            print('[mission] stopped before it started', flush=True)
            return
        self.t0 = time.monotonic()
        if self.mode == 'zones':
            self.points = self.zone_points()
            self.say(f'MISSION START - runs {limit}: start -> excavation -> construction -> '
                     f'excavation -> ...{self.wait_text(" (", ")")}')
        else:
            self.say(f'MISSION READY - runs {limit}. Waiting for YOUR points:')
            print(HOW_TO.format(w=self.wait_text(', ')), flush=True)
        self.show_points()
        if self.home:
            end = time.monotonic() + 3.0              # let rover_base connect first
            while rclpy.ok() and time.monotonic() < end and self.act.get_subscription_count() == 0:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.act.publish(String(data='home'))
            self.say('actuator HOME (fully retracting, ~52 s)')
        try:
            self.loop()
        except KeyboardInterrupt:
            self.stop_rover()
        self.summary()

    def loop(self):
        i, r0, note, rnd = self.start_index, None, time.monotonic(), 0
        while rclpy.ok():
            if self.take_new_list():                      # new points / Cancel from RViz
                i, r0, note, rnd = self.start_index, None, time.monotonic(), 0
                self.show_points()
            if not self.points:                           # waiting for YOUR points
                if time.monotonic() - note > 120.0:
                    note = time.monotonic()
                    self.say('still waiting for your points (RViz: "Waypoint / Nav Through Poses '
                             'Mode" -> "Nav2 Goal" clicks -> "Start Waypoint Following")')
                rclpy.spin_once(self, timeout_sec=0.1)
                continue
            if r0 is None:                                # a new round starts
                estimate = sum(self.times) / len(self.times) if self.times else \
                    self.first_estimate
                if self.left() < estimate:
                    self.say(f'{self.left():.0f} s left < one round (~{estimate:.0f} s) - not '
                             'starting another round')
                    break
                r0 = self.clock()
            p, n = self.points[i], len(self.points)
            self.show_points(i)
            self.feedback(i)
            self.say((f'ROUND {rnd + 1}: ' if n > 1 else '') + f'driving to {p["name"]}' +
                     (f' ({i + 1} of {n})' if p['act'] is None and n > 1 else ''))
            got = self.drive(p)
            if got == 'changed':
                continue
            if not got:
                self.say(f'   stopped before reaching {p["name"]}')
                break
            self.at_point(p)
            if self.interrupted():
                continue
            i += 1
            if i < n:
                continue
            if n == 1 and self.list_handle is not None:   # one point: nothing to repeat
                self.finish(self.list_handle, 'done')
                self.list_handle, self.points = None, []
                self.show_points()
                self.say('   done - waiting for new points')
                i, r0 = 0, None
                continue
            rnd += 1
            self.cycles += 1
            self.times.append(self.clock() - r0)
            left = '' if self.run_time <= 0 else f'  -  {self.left():.0f} s left'
            self.say(f'ROUND {rnd} DONE in {self.times[-1]:.0f} s{left}')
            i, r0 = 0, None
        self.act.publish(String(data='stop'))
        self.end_lists()

    def summary(self):
        print('\n================ MISSION SUMMARY ================', flush=True)
        print(f' rounds completed (every point of a list visited): {self.cycles}', flush=True)
        for i, t in enumerate(self.times, 1):
            print(f'   round {i}: {t:5.0f} s', flush=True)
        print(f' total time: {self.clock():.0f} s', flush=True)


def _stop_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    # take over Ctrl+C ourselves, so ROS is still running when we cancel the drive.
    # SIGTERM (e.g. 'kill', closing the launch) is treated exactly like Ctrl+C: the rover stops.
    signal.signal(signal.SIGINT, _stop_signal)
    signal.signal(signal.SIGTERM, _stop_signal)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Mission()
    try:
        node.run()
    except RuntimeError as e:
        print(f'MISSION ABORTED: {e}', flush=True)
        node.act.publish(String(data='stop'))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
