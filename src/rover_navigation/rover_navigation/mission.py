"""
mission: the AUTONOMOUS run. Repeats excavation -> construction cycles until YOU stop it.
From the Starting zone: start -> excavation -> construction -> excavation -> construction -> ...

    ros2 launch rover_navigation real_nav.launch.py mission:=true   # ONE command: starts it too
    ros2 run rover_navigation mission                       # runs until Ctrl+C
    ros2 run rover_navigation mission --ros-args -p run_time:=600.0
    ros2 run rover_navigation mission --ros-args -p actuator:=true     # WITH dig / dump

STOP: press Ctrl+C in this terminal -> the current drive is cancelled (rover stops), the actuator
gets "stop", and the summary is printed. (run_time > 0 adds an automatic time limit.)

ACTUATOR IS SKIPPED by default (actuator:=false): the rover only drives the cycles.
With -p actuator:=true: at the start the actuator is HOMED (fully retracted, ~27 s) while the rover drives to the first
excavation - the Arduino can only estimate the actuator position by time.

One cycle:
    1. drive to the EXCAVATION zone   (Nav2, camera VSLAM, avoids rocks)
    2. WAIT there zone_wait (30 s)    (with actuator:=true the actuator EXTENDS = dig, in that time)
    3. drive to the CONSTRUCTION zone
    4. WAIT there zone_wait (30 s)    (with actuator:=true the actuator RETRACTS = dump)
Paths: straight lines, only on floor the camera has seen (the path grows while driving).

Time limit (only if run_time > 0): a new cycle only starts if the time left is enough for a
whole cycle (average so far, or `first_cycle_estimate`) - a load dug but never dumped scores nothing.

Actuator: publishes "home" / "extend" / "retract" / "stop" on /actuator/command (std_msgs/String)
and waits until /actuator/state says "stopped" at the end (/actuator/position 1.0 or 0.0), from
rover_base (real rover). No actuator feedback (simulation) -> it just waits dig_time / dump_time.

Output (terminal): every step with the clock, and a summary at the end.
"""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

from rover_navigation.go_to_zone import ZONES

ARENA = (9.0, 5.0)                    # m, inner size (x towards excavation, y)


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        p = self.declare_parameter
        p('run_time', 0.0)                # s, 0 = no limit: run until Ctrl+C
        p('dig_time', 27.0)               # s, actuator fully extends (25 s + end push), timed
        p('dump_time', 27.0)              # s, actuator fully retracts                   wait
        p('actuator', False)              # False = skip dig / dump (drive the cycles only)
        p('home_at_start', True)          # retract the actuator fully at the start
        p('first_cycle_estimate', 300.0)  # s, used until one cycle has been timed
        p('goal_attempts', 3)             # tries per drive (keep_trying: false)
        p('keep_trying', True)            # never give up on a zone: retry until Ctrl+C / time up
        p('ready_timeout', 300.0)         # s to wait for Nav2 + rover position at the start
        p('zone_wait', 30.0)              # s the rover stays at each zone (dig / dump time)
        p('stall_time', 45.0)             # s without getting closer -> look around / retry
        p('wall_clearance', 0.9)          # m: zone goals at least this far from the arena walls
        p('back_out', True)               # wedged (can't turn): reverse 30 cm along the way in
        p('arrive_tolerance', 0.45)       # m from the zone centre = arrived
        p('zone_radius', 0.8)             # m: centre blocked (rock) -> this close is in the zone
        g = lambda n: self.get_parameter(n).value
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
        self.create_subscription(Float32, '/actuator/position', self.on_act_pos, 10)
        self.create_subscription(String, '/actuator/state', self.on_act_state, 10)
        self.t0 = None
        self.active = None                # current Nav2 goal handle (cancelled on Ctrl+C)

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
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def tf_xy(self, target, source):
        end = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tf.can_transform(target, source, Time()):
                return self.tf.lookup_transform(target, source, Time()).transform
        raise RuntimeError(f'no TF {target} <- {source} (is navigation running?)')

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

    def navigate(self, x, y, yaw):
        """One Nav2 goal (map frame). Returns the result status (4 = SUCCEEDED), None = rejected,
        'time' = run time over (drive cancelled)."""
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
        self.active = handle
        res = handle.get_result_async()
        best, t_best, t_check = float('inf'), time.monotonic(), 0.0
        while rclpy.ok() and not res.done():
            rclpy.spin_once(self, timeout_sec=0.1)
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
        return res.result().status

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
        q = r.rotation
        return (r.translation.x, r.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def drive(self, zone):
        """Drive to a zone. Returns True when arrived. Cancels if the run time ends.
        keep_trying: a failed drive is retried (after a short pause) until it arrives.

        Known floor only (default): while the zone is on floor the camera has not seen yet, Nav2's
        path ends at the EDGE of the seen floor, facing the zone; the path grows as the camera
        sees more. If Nav2 stops at such an edge ("succeeded" but not at the zone), the drive is
        simply continued; no progress -> the rover looks left / right to see more floor."""
        gx, gy = ZONES[zone]
        # keep the goal off the arena walls (9 x 5 m): a rover right next to a wall cannot turn,
        # and a small position error then looks like a collision (construction zone: y 0.75)
        c = self.wall_clear
        gx, gy = min(max(gx, c), ARENA[0] - c), min(max(gy, c), ARENA[1] - c)
        attempt, best, stuck, edge_note, wedged = 0, float('inf'), 0, 0.0, 0
        while attempt < self.attempts or self.keep_trying:
            if self.left() <= 0:
                return False
            w = self.tf_xy('map', 'world')
            q = w.rotation
            wyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            mx = w.translation.x + math.cos(wyaw) * gx - math.sin(wyaw) * gy
            my = w.translation.y + math.sin(wyaw) * gx + math.cos(wyaw) * gy
            rx, ry, _ = self.rover()
            status = self.navigate(mx, my, math.atan2(my - ry, mx - rx))
            if status == 'time':
                return False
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
                    self.say(f'   {zone} centre is blocked - stopping {dist:.2f} m from it, '
                             'inside the zone')
                    return True
                if stuck == 0:
                    if time.monotonic() - edge_note > 10.0:
                        edge_note = time.monotonic()
                        self.say(f'   at the edge of the seen floor, {dist:.1f} m from {zone}: '
                                 'looking further')
                    self.wait(1.0)                         # let the camera map catch up
                elif stuck in (2, 3):                      # look left, then right: more floor
                    turn = math.pi / 2 if stuck == 2 else -math.pi / 2
                    self.say(f'   no seen floor closer to {zone} ({dist:.1f} m) - turning '
                             f'{"left" if turn > 0 else "right"} to look')
                    self.navigate(rx, ry, ryaw + turn)
                    self.wait(1.5)
                elif stuck >= 4:
                    attempt += 1
                    of = '' if self.keep_trying else f'/{self.attempts}'
                    self.say(f'   no way to {zone} found on the seen floor (attempt {attempt}{of})'
                             ' - waiting, then trying again')
                    stuck = 1
                    self.wait(5.0)
                else:
                    self.wait(2.0)
                continue
            attempt += 1
            of = '' if self.keep_trying else f'/{self.attempts}'
            self.say(f'   could not reach {zone} (attempt {attempt}{of}' +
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

    def at_zone(self, zone, command, seconds, label):
        """Stay at the zone zone_wait seconds (the actuator works in that time if it is on)."""
        t0 = time.monotonic()
        self.say(f'   ARRIVED at {zone} - waiting {self.zone_wait:.0f} s')
        if self.use_act:
            self.actuator(command, seconds, label)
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
        self.say('STOPPED by you (Ctrl+C): drive cancelled, rover stopped')

    def run(self):
        limit = 'until you press Ctrl+C' if self.run_time <= 0 else f'{self.run_time / 60:.1f} min'
        try:
            self.wait_ready()
        except KeyboardInterrupt:
            print('[mission] stopped before it started', flush=True)
            return
        self.say(f'MISSION START - runs {limit}: start -> excavation -> construction -> '
                 f'excavation -> ... ({self.zone_wait:.0f} s at each zone)')
        self.t0 = time.monotonic()
        if self.home:
            end = time.monotonic() + 3.0              # let rover_base connect first
            while rclpy.ok() and time.monotonic() < end and self.act.get_subscription_count() == 0:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.act.publish(String(data='home'))
            self.say('actuator HOME (fully retracting, ~27 s) while driving to excavation')
        self.cycles, self.times = 0, []
        try:
            self.loop()
        except KeyboardInterrupt:
            self.stop_rover()
        self.summary()

    def loop(self):
        cycles, times = self.cycles, self.times
        while rclpy.ok():
            estimate = sum(times) / len(times) if times else self.first_estimate
            if self.left() < estimate:
                self.say(f'{self.left():.0f} s left < one cycle (~{estimate:.0f} s) - not starting '
                         'another cycle')
                break
            c0 = self.clock()
            self.say(f'CYCLE {cycles + 1}: driving to EXCAVATION')
            if not self.drive('excavation'):
                self.say('   stopped before reaching excavation')
                break
            self.at_zone('EXCAVATION', 'extend', self.dig_time, '   DIG')
            self.say(f'CYCLE {cycles + 1}: driving to CONSTRUCTION')
            if not self.drive('construction'):
                self.say('   stopped before reaching construction (load not dumped)')
                break
            self.at_zone('CONSTRUCTION', 'retract', self.dump_time, '   DUMP')
            cycles += 1
            self.cycles = cycles
            times.append(self.clock() - c0)
            left = '' if self.run_time <= 0 else f'  -  {self.left():.0f} s left'
            self.say(f'CYCLE {cycles} DONE in {times[-1]:.0f} s{left}')
        self.act.publish(String(data='stop'))

    def summary(self):
        print('\n================ MISSION SUMMARY ================', flush=True)
        print(f' cycles completed (dug AND dumped): {self.cycles}', flush=True)
        for i, t in enumerate(self.times, 1):
            print(f'   cycle {i}: {t:5.0f} s', flush=True)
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
