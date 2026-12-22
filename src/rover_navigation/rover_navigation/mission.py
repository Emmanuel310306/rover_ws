"""
mission: the AUTONOMOUS run. Repeats excavation -> construction cycles until YOU stop it.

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
    2. DIG:  linear actuator fully EXTENDS   (25 s, SmartElex 15D on the Arduino)
    3. drive to the CONSTRUCTION zone
    4. DUMP: linear actuator fully RETRACTS  (25 s)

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
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

from rover_navigation.go_to_zone import ZONES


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
        p('goal_attempts', 3)             # tries per drive before skipping
        g = lambda n: self.get_parameter(n).value
        self.run_time, self.dig_time, self.dump_time = g('run_time'), g('dig_time'), g('dump_time')
        self.first_estimate, self.attempts = g('first_cycle_estimate'), g('goal_attempts')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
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

    def drive(self, zone):
        """Drive to a zone. Returns True when arrived. Cancels if the run time ends."""
        gx, gy = ZONES[zone]
        for attempt in range(1, self.attempts + 1):
            if self.left() <= 0:
                return False
            w = self.tf_xy('map', 'world')
            q = w.rotation
            wyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            mx = w.translation.x + math.cos(wyaw) * gx - math.sin(wyaw) * gy
            my = w.translation.y + math.sin(wyaw) * gx + math.cos(wyaw) * gy
            r = self.tf_xy('map', 'base_footprint')
            yaw = math.atan2(my - r.translation.y, mx - r.translation.x)
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
            if not self.nav.wait_for_server(timeout_sec=20.0):
                raise RuntimeError('Nav2 is not running (no navigate_to_pose server)')
            send = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send)
            handle = send.result()
            self.active = handle
            if not handle.accepted:
                self.say(f'   goal to {zone} rejected (attempt {attempt})')
                continue
            res = handle.get_result_async()
            while rclpy.ok() and not res.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.left() <= 0:                       # time is up: stop the rover
                    self.say('   TIME UP - cancelling the drive, rover stops')
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.0)
                    return False
            self.active = None
            if res.result().status == 4:                   # SUCCEEDED
                return True
            self.say(f'   could not reach {zone} (attempt {attempt}/{self.attempts}), retrying')
            self.wait(2.0)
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
        self.say(f'MISSION START - runs {limit}')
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
            self.actuator('extend', self.dig_time, '   DIG')
            self.say(f'CYCLE {cycles + 1}: driving to CONSTRUCTION')
            if not self.drive('construction'):
                self.say('   stopped before reaching construction (load not dumped)')
                break
            self.actuator('retract', self.dump_time, '   DUMP')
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
