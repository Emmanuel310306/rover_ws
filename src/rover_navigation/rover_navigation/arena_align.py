"""
arena_align: the judges may put the rover ANYWHERE in the Starting zone, facing ANY way. This finds
out where it is from the ArUco tags on the Starting-zone walls and turns it to face the Excavation
zone. No compass. Started by real_nav / sim_nav with tag_align:=true; mapping and Nav2 wait for it.

  1 SEARCH    look; no 2 tags in view -> turn ~35 deg (or, if it sees one, to where
              the others must be), STOP, look again ... (a firm turn, because a
              gentle one stalls: the wheels must be dragged sideways; and sharp pictures, because
              it looks only while standing). Never 2 at once in a full turn -> back to the best
              single tag.
  2 LOCK      stand still 2 s (no motion blur), 5 clean images (error < 1.5 px) that agree
              -> x, y, heading in the arena
  3 ALIGN     turn the short way to heading 0 (= Excavation zone), gyro as feedback
  4 VERIFY    stand still 2 s, check the heading, correct it if it is off. Gyro and camera odometry
              must agree on how far it turned - if not, back to 1 (3 tries)
  -> "ARENA ALIGNED" in the log + result file. The launch file then starts odometry AT this pose,
     so the map lines up with the arena; 5 (drive, avoid rocks) is the normal navigation.

Turning slips the rover sideways: between LOCK and the end the camera odometry measures that.
If the tags are not found the rover stops, and navigation does NOT start (it would drive blind).

Tags: config/start_tags.yaml.   Status: ros2 topic echo /arena_align/status
Window with the camera picture + the tags it sees: align_view (started by the launch file).
Every run leaves its pictures + a log of the turning in ~/.ros/arena_align/ (last run only).
"""
import glob
import math
import os
import sys

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rover_navigation.pit_detector import quat_to_matrix
from rover_navigation.tag_pose import TagSolver, matrix, rot, wrap

RCLError = rclpy_implementation.RCLError
RESULT = os.path.expanduser('~/.ros/arena_start.yaml')
DEBUG_DIR = os.path.expanduser('~/.ros/arena_align')


class Failed(Exception):
    pass


def to_gray(m):
    """sensor_msgs/Image -> gray uint8 (ZED: bgra8, Gazebo: rgb8)."""
    ch = {'mono8': 1, 'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(m.encoding)
    if ch is None:
        raise Failed(f'camera picture format {m.encoding} is not supported')
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
    if ch == 1:
        return a.copy()
    a = a.reshape(m.height, m.width, ch).astype(np.float32)
    r, b = (2, 0) if m.encoding.startswith('bgr') else (0, 2)
    return (0.299 * a[..., r] + 0.587 * a[..., 1] + 0.114 * a[..., b]).astype(np.uint8)


def scrambled(gray):
    """True = the USB link garbles the picture (lines shifted / mixed). Neighbouring picture lines
    are nearly the same in any real scene: share of lines that are not, good 0 %, garbled 77 %."""
    g = cv2.resize(gray, (640, gray.shape[0] // 2), interpolation=cv2.INTER_NEAREST).astype(np.float32)
    return float((np.abs(np.diff(g, axis=0)).mean(1) > 25).mean()) > 0.35


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


class ArenaAlign(Node):
    def __init__(self):
        super().__init__('arena_align')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.solver = TagSolver(g('tags_file', ''))
        self.map0 = [float(v) for v in g('map_origin', [1.0, 4.0, 0.0])]   # arena x, y, yaw of 'map'
        self.base = g('base_frame', 'base_footprint')
        self.turn_speed = g('turn_speed', 1.5)             # rad/s command (the wheels slip: the rover
        #                                                    really turns about half as fast)
        self.max_cmd = g('max_turn_cmd', 2.8)              # does not move: push harder, up to this
        self.step = math.radians(g('search_step_deg', 35.0))
        self.hold = g('hold_time', 2.0)
        self.need = g('frames', 5)
        self.max_err = g('max_error_px', 1.5)
        self.max_split = math.radians(g('gyro_check_deg', 3.0))   # gyro <-> odometry after a turn
        self.tries = g('tries', 3)
        self.tol = math.radians(g('heading_tolerance_deg', 2.0))
        # navigation knows the exact heading anyway: a few degrees left over do no harm
        self.accept = math.radians(g('heading_accept_deg', 6.0))
        self.turns = g('search_turns', 3)                  # full turns before giving up
        self.reset_vo = g('reset_odom_service', '')        # simulation: visual odometry reset
        self.odom_tf = g('odom_tf_frame', '')              # simulation: odometry from TF, which goes
        #                                                    on with the wheels if the camera is lost
        self.result = os.path.expanduser(g('result_file', RESULT))
        self.img = self.info = self.odom = None
        self.gyro_yaw, self.gyro_rate, self.gyro_t, self.gyro_rx = 0.0, 0.0, None, None
        self.R_imu = None
        self.odd = set()                                   # tags seen that do not fit the layout
        self.coast = 0.2                                   # s it goes on turning after 'stop' (learned)
        self.bad_pics = 0
        self.t_start, self.n_pic = None, 0
        os.makedirs(DEBUG_DIR, exist_ok=True)
        for old in glob.glob(os.path.join(DEBUG_DIR, 'look_*.jpg')):
            os.remove(old)                                 # pictures of the previous run
        self.log = open(os.path.join(DEBUG_DIR, 'turning.csv'), 'w')
        self.log.write('time_s,command_rad_s,measured_rad_s,heading_deg\n')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd = self.create_publisher(TwistStamped, g('cmd_topic', '/diff_drive_controller/cmd_vel'), 10)
        self.status = self.create_publisher(String, '/arena_align/status', latched)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, '/arena_align/pose', latched)
        newest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        self.create_subscription(Image, g('image_topic', '/zed/zed_node/rgb/color/rect/image'),
                                 lambda m: setattr(self, 'img', m), newest)
        self.create_subscription(CameraInfo, g('camera_info_topic', '/zed/zed_node/rgb/color/rect/camera_info'),
                                 lambda m: setattr(self, 'info', m), newest)
        self.create_subscription(Odometry, g('odom_topic', '/zed/zed_node/odom'),
                                 self.on_odom, qos_profile_sensor_data)
        imu = g('imu_topic', '')                           # '' = heading from the odometry
        if imu:
            self.create_subscription(Imu, imu, self.on_imu, qos_profile_sensor_data)

    # ---- small helpers ---------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, step, text, warn=False):
        if warn:                       # two lines: rclpy wants one severity per code line
            self.get_logger().warn(f'{step}: {text}')
        else:
            self.get_logger().info(f'{step}: {text}')
        self.status.publish(String(data=f'{step}: {text}'))

    def drive(self, w):
        m = TwistStamped()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.base
        m.twist.angular.z = float(w)                       # linear.x stays 0: spin on the spot
        self.cmd.publish(m)

    def tick(self, w=0.0, dt=0.05):
        """Send one command and let messages in for dt seconds."""
        self.drive(w)
        end = self.now() + dt
        while self.now() < end:
            if not rclpy.ok():
                raise KeyboardInterrupt
            rclpy.spin_once(self, timeout_sec=0.01)

    def stand(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            self.tick()

    def frame(self, child):
        t = self.tf.lookup_transform(self.base, child, Time()).transform      # base -> child
        return matrix(quat_to_matrix(t.rotation), (t.translation.x, t.translation.y, t.translation.z))

    def on_imu(self, m):
        if self.R_imu is None:
            try:
                self.R_imu = self.frame(m.header.frame_id)[:3, :3]
            except Exception:                              # noqa: BLE001  camera TF not there yet
                return
        w = m.angular_velocity
        t, self.gyro_rate = sec(m.header.stamp), float(self.R_imu[2] @ (w.x, w.y, w.z))
        if self.gyro_t is not None and 0 < t - self.gyro_t < 0.5:
            self.gyro_yaw += self.gyro_rate * (t - self.gyro_t)
        self.gyro_t, self.gyro_rx = t, self.now()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        if q.w or q.x or q.y or q.z:                       # all 0 = "tracking lost"
            self.odom = m

    def odom_base(self):
        """Rover pose (4x4) in the odometry's own frame."""
        if self.odom_tf:
            t = self.tf.lookup_transform(self.odom_tf, self.base, Time()).transform
            return matrix(quat_to_matrix(t.rotation),
                          (t.translation.x, t.translation.y, t.translation.z))
        p = self.odom.pose.pose
        T = matrix(quat_to_matrix(p.orientation), (p.position.x, p.position.y, p.position.z))
        child = self.odom.child_frame_id
        return T if child in ('', self.base) else T @ np.linalg.inv(self.frame(child))

    def gyro_ok(self):
        return self.gyro_rx is not None and self.now() - self.gyro_rx < 0.5

    def heading(self):
        """Any continuous heading: gyro if there is one, else the odometry."""
        if self.gyro_ok():
            return self.gyro_yaw
        return yaw_of(self.odom_base())

    def odom_age(self):
        if self.odom_tf:
            return self.now() - sec(self.tf.lookup_transform(self.odom_tf, self.base, Time()).header.stamp)
        return self.now() - sec(self.odom.header.stamp)

    def fresh(self):
        """Odometry must be alive, or the rover would turn without knowing how far: stand still
        until it is back. -> True if it had to wait."""
        if self.odom_age() < 1.0:
            return False
        self.say('WAIT', 'the camera odometry paused - standing still until it is back', warn=True)
        end = self.now() + 15.0
        while self.odom_age() > 0.4:
            self.tick()
            if self.now() > end:
                raise Failed('the camera odometry stopped (camera unplugged?)')
        return True

    # ---- the tags --------------------------------------------------------------------------
    def look(self, after=0.0):
        """Newest camera picture -> {tag: corners}; None = no new picture since `after`."""
        m, self.img = self.img, None
        if m is None or sec(m.header.stamp) <= after:
            return None, None
        gray = to_gray(m)
        if scrambled(gray):
            self.bad_pics += 1
            if self.bad_pics == 1:
                self.say('WAIT', 'the camera picture is SCRAMBLED (USB)', warn=True)
            if self.bad_pics > 30:
                raise Failed('the camera picture is SCRAMBLED: push the ZED plug in fully, other USB 3 '
                             'port, no hub / extension, other cable.')
            return None, None
        self.bad_pics = 0
        seen = self.solver.detect(gray)
        self.last_gray = gray
        return m, seen

    def look_here(self, need, pictures=4):
        """Standing still: a few sharp pictures. -> (tags in the best one, usable?, how central,
        rover pose from it)"""
        t0, best, n = self.now(), ((), False, 0.0, None), 0
        while n < pictures:
            self.tick()
            if self.now() - t0 > 5.0 and not self.bad_pics:
                raise Failed('no camera picture for 5 s: is the ZED still plugged in (USB 3)?')
            m, seen = self.look(after=t0)
            if m is None:
                continue
            n += 1
            if not seen:
                continue
            p = self.solve(m, seen)
            ok = p is not None and p['err'] < 2 * self.max_err
            if not ok:
                self.odd |= set(seen)
            margin = min(min(c[:, 0].min(), m.width - c[:, 0].max()) for c in seen.values()) / m.width
            best = max(best, (tuple(sorted(seen)), ok, margin, p), key=lambda b: (b[1], len(b[0]), b[2]))
            if ok and len(seen) >= need:
                break
        if n and self.n_pic < 60:                          # for finding out what went wrong
            self.n_pic += 1
            cv2.imwrite(os.path.join(DEBUG_DIR, f'look_{self.n_pic:02d}_tags_'
                                     f'{"-".join(map(str, best[0])) or "none"}.jpg'),
                        cv2.resize(self.last_gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
        return best

    def solve(self, m, seen):
        K = np.array(self.info.k, float).reshape(3, 3)
        D = np.array(self.info.d, float) if len(self.info.d) else np.zeros(5)
        return self.solver.solve(seen, K, D, self.frame(m.header.frame_id))

    # ---- turning ---------------------------------------------------------------------------
    def turn_by(self, angle):
        """One firm turn (rad, + = left), then stand still. The Arduino builds up motor power only
        slowly when the wheels are held by the floor, so a gentle command stalls: start firm, push
        harder until it moves, and stop early by what it is known to coast. -> angle really turned"""
        way, left = math.copysign(1.0, angle), abs(angle)
        last, t0 = self.heading(), self.now()
        told, moved, rate, still, cmd = t0, 0.0, 0.0, t0, 0.0
        while left - moved > self.coast * max(rate, 0.0) and left - moved > math.radians(0.5):
            if self.fresh():                               # odometry paused, rover stood still
                last, told, still, rate = self.heading(), self.now(), self.now(), 0.0
            slow = left - moved < math.radians(25)
            base = min(self.turn_speed, 1.0) if slow else self.turn_speed
            waiting = self.now() - still
            cmd = min(self.max_cmd, base + 2.0 * max(0.0, waiting - 0.3))
            self.tick(way * cmd)
            h, now = self.heading(), self.now()
            step, dt = way * wrap(h - last), max(now - told, 1e-3)   # real time: a tick can take longer
            moved, last, told = moved + step, h, now
            rate = way * self.gyro_rate if self.gyro_ok() else rate + min(1.0, dt / 0.15) * (step / dt - rate)
            self.write_log(way * cmd, way * rate, h)
            if rate > 0.15:
                still = now
            if now - still > 6.0:
                raise Failed('the rover does not turn (motor power? E-stop? Arduino USB?)')
            if rate < -0.3 and moved < -math.radians(20):
                raise Failed('the rover turns the WRONG WAY: left and right are swapped (rover_base.yaml '
                             'swap_sides / invert_drive)')
            if now - t0 > 25.0:
                raise Failed('turning takes far too long (battery low? wheel stuck?)')
        at_stop, rate_stop, end = moved, rate, self.now() + 0.6
        while self.now() < end:
            self.tick()
            h = self.heading()
            moved, last = moved + way * wrap(h - last), h
            self.write_log(0.0, self.gyro_rate if self.gyro_ok() else 0.0, h)
        if rate_stop > 0.3:
            self.coast += 0.5 * (min(0.6, max(0.03, (moved - at_stop) / rate_stop)) - self.coast)
        return way * moved

    def turn_to(self, goal):
        """Turn to `goal` (in heading() values), short way round."""
        for _ in range(4):
            e = wrap(goal - self.heading())
            if abs(e) <= self.tol:
                return
            self.turn_by(e)

    def write_log(self, cmd, rate, h):
        t = self.now()
        self.t_start = self.t_start or t
        self.log.write(f'{t - self.t_start:.2f},{cmd:.2f},{rate:.2f},{math.degrees(h):.1f}\n')
        self.log.flush()

    # ---- the steps -------------------------------------------------------------------------
    def wait_ready(self):
        self.say('WAIT', 'for the camera, its odometry and the wheels ...')
        t0, told = self.now(), 0
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            miss = [n for n, ok in (('camera picture', self.img), ('camera_info', self.info),
                                    ('camera odometry', self.odom),
                                    ('wheel driver', self.cmd.get_subscription_count())) if not ok]
            if not miss:
                try:
                    self.frame(self.img.header.frame_id)
                    self.odom_base()
                    return self.stand(0.5)
                except Exception as e:                     # noqa: BLE001
                    miss = [f'camera position on the rover ({e})']
            if self.now() - t0 > 10 * (told + 1):
                told += 1
                self.say('WAIT', 'still no ' + ', '.join(miss), warn=True)

    def lock(self):
        """Standing still: pose from several clean pictures that agree. None = not good enough."""
        self.drive(0.0)
        t0 = self.now()
        good, odo = [], []
        while self.now() - t0 < self.hold + 3.0:
            self.tick()
            m, seen = self.look(after=t0 + 0.6)            # 0.6 s: rover has stopped shaking
            if not seen:
                continue
            s = self.solve(m, seen)
            if s and s['err'] < self.max_err:
                good.append(s)
                odo.append(self.odom_base())
            if len(good) >= self.need and self.now() - t0 >= self.hold:
                break
        if len(good) < self.need:
            return None
        x, y = (float(np.median([s[k] for s in good])) for k in 'xy')
        y0 = good[0]['yaw']
        yaw = wrap(y0 + float(np.median([wrap(s['yaw'] - y0) for s in good])))
        spread = np.median([math.hypot(s['x'] - x, s['y'] - y) for s in good])
        turn = np.median([abs(wrap(s['yaw'] - yaw)) for s in good])
        if spread > 0.04 or turn > math.radians(2.0):
            return None
        o = odo[-1]                                        # same moment in the odometry frame
        oy = wrap(yaw - yaw_of(o[:3, :3]))                 # arena <- odometry (flat floor)
        R = rot(oy)
        self.T = matrix(R, np.array([x, y, 0.0]) - R @ o[:3, 3])
        self.lock_gyro = self.gyro_yaw - yaw if self.gyro_ok() else None
        self.lock_xy = (x, y)
        tags = sorted({i for s in good for i in s['tags']})
        self.say('2 LOCK', f'x {x:.2f} y {y:.2f} m, heading {math.degrees(yaw):.0f} deg  (tags {tags}, '
                 f"error {np.median([s['err'] for s in good]):.2f} px, {len(good)} pictures)")
        return x, y, yaw

    def where(self):
        """Rover in the arena now = locked pose + what the odometry measured since."""
        B = self.T @ self.odom_base()
        return float(B[0, 3]), float(B[1, 3]), yaw_of(B[:3, :3])

    def find_and_lock(self):
        for n in range(1, self.turns + 1):
            self.say('1 SEARCH', f'looking for the start tags (turn {n} of {self.turns}): turn a bit, stop, '
                     'look ...')
            turned, best, aimed = 0.0, None, False
            while turned < math.radians(360):
                tags, ok, margin, p = self.look_here(2)
                here = f'after {math.degrees(turned):.0f} deg: '
                if not tags:
                    self.say('1 SEARCH', here + 'no tag in the picture')
                else:
                    self.say('1 SEARCH', here + f'sees tag {", ".join(map(str, tags))}'
                             + ('' if ok else ' - does not fit the layout'))
                if ok and len(tags) >= 2:
                    p = self.lock()
                    if p:
                        return p
                elif ok and (best is None or margin > best[0]):
                    best = (margin, self.heading())
                if ok and len(tags) == 1 and not aimed:    # one tag tells roughly where the others
                    aimed = True                           # are: turn straight to the middle of them
                    cx, cy = np.mean([T[:2, 3] for T in self.solver.tags.values()], axis=0)
                    e = wrap(math.atan2(cy - p['y'], cx - p['x']) - p['yaw'])
                    if abs(e) > math.radians(10):
                        self.turn_by(e)
                        continue
                turned += abs(self.turn_by(self.step))
            if best:
                self.say('1 SEARCH', 'no two tags fitted well enough - using the best single tag')
                self.turn_to(best[1])
                p = self.lock()
                if p:
                    return p
            self.say('1 SEARCH', 'no usable tag in a full turn' + self.hint(), warn=True)
        raise Failed('no usable start tags.' + (self.hint() or ' Are tags 0-3 on the walls, in view of '
                                                'the camera, not covered, no glare?')
                     + ' What the camera saw: ~/.ros/arena_align/')

    def hint(self):
        return '' if not self.odd else (
            f' - SAW tags {sorted(self.odd)} but they do not fit the layout: are they upright (not '
            'turned sideways), 160 mm, and where config/start_tags.yaml says?')

    def odometry_fault(self, x, y, yaw):
        """The turn moved the rover out of sight of the tags: is what the odometry says about it
        believable? Text = no."""
        if self.lock_gyro is not None and self.gyro_ok():
            d = wrap(self.gyro_yaw - self.lock_gyro - yaw)
            if abs(d) > self.max_split:
                return f'gyro and camera odometry differ by {abs(math.degrees(d)):.0f} deg'
        d = math.hypot(x - self.lock_xy[0], y - self.lock_xy[1])
        if d > 0.7:
            return f'the odometry jumped {d:.1f} m while turning on the spot'
        return ''

    def align(self):
        """-> final pose, or None = odometry not believable, search again."""
        for n in range(4):
            _, _, yaw = self.where()
            if abs(yaw) <= self.tol:
                break
            if n == 0:
                self.say('3 ALIGN', f'turning {-math.degrees(yaw):.0f} deg to face the Excavation zone')
            self.turn_to(wrap(self.heading() - yaw))
            self.stand(0.4)                                # let the odometry catch up
            if self.odometry_fault(*self.where()):
                break
        self.say('4 VERIFY', f'standing still for {self.hold:.0f} s')
        self.stand(self.hold)
        x, y, yaw = self.where()
        fault = self.odometry_fault(x, y, yaw)
        if fault:
            self.say('4 VERIFY', fault + ' - looking for the tags again', warn=True)
            return None
        if abs(yaw) > self.accept:
            raise Failed(f'heading is still {math.degrees(yaw):.1f} deg off')
        if not self.solver.in_zone(x, y, 0.35):
            raise Failed(f'the rover seems to have left the Starting zone (x {x:.2f} y {y:.2f})')
        return x, y, yaw

    def finish(self, x, y, yaw):
        """Result in arena metres -> 'map' frame, for the launch file."""
        M = np.linalg.inv(matrix(rot(self.map0[2]), (self.map0[0], self.map0[1], 0.0)))
        B, Z = M @ matrix(rot(yaw), (x, y, 0.0)), M @ self.T
        out = {'arena': {'x': x, 'y': y, 'yaw': yaw},
               'map': {'x': float(B[0, 3]), 'y': float(B[1, 3]), 'yaw': yaw_of(B[:3, :3])},
               # where the camera odometry's own frame sits in the map
               'odom_frame': {'x': float(Z[0, 3]), 'y': float(Z[1, 3]), 'z': float(Z[2, 3]),
                              'yaw': yaw_of(Z[:3, :3])}}
        os.makedirs(os.path.dirname(self.result), exist_ok=True)
        with open(self.result + '.tmp', 'w') as f:
            yaml.safe_dump(out, f, sort_keys=False)
        os.replace(self.result + '.tmp', self.result)
        if self.reset_vo:
            self.reset_visual_odometry(out['map'])
        p = PoseWithCovarianceStamped()
        p.header.stamp, p.header.frame_id = self.get_clock().now().to_msg(), 'world'
        p.pose.pose.position.x, p.pose.pose.position.y = x, y
        p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        p.pose.covariance[0] = p.pose.covariance[7] = 0.03 ** 2
        p.pose.covariance[35] = math.radians(1.5) ** 2
        self.pose.publish(p)
        self.say('ARENA ALIGNED', f'x {x:.2f} y {y:.2f} m, heading {math.degrees(yaw):.1f} deg '
                 '- autonomy starts now')

    def reset_visual_odometry(self, b):
        from rtabmap_msgs.srv import ResetPose
        cli = self.create_client(ResetPose, self.reset_vo)
        if not cli.wait_for_service(timeout_sec=10.0):
            raise Failed(f'{self.reset_vo} is not there')
        fut = cli.call_async(ResetPose.Request(x=b['x'], y=b['y'], yaw=b['yaw']))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if not fut.done():
            raise Failed('visual odometry did not take the start pose')
        end = self.get_clock().now() + Duration(seconds=10.0)
        while self.get_clock().now() < end:                # wait until it really reports it
            self.tick()
            o = self.odom_base()
            if (math.hypot(o[0, 3] - b['x'], o[1, 3] - b['y']) < 0.05
                    and abs(wrap(yaw_of(o[:3, :3]) - b['yaw'])) < math.radians(3)):
                return
        raise Failed('visual odometry did not take the start pose')


def main():
    rclpy.init()
    n, code = ArenaAlign(), 0
    if os.path.exists(n.result):
        os.remove(n.result)                                # never reuse the last run's start pose
    try:
        n.wait_ready()
        for _ in range(n.tries):
            n.find_and_lock()
            pose = n.align()
            if pose:
                break
        else:
            raise Failed('the camera odometry cannot be trusted (picture too dark, blurred or '
                         'covered? laptop too busy?).')
        n.finish(*pose)
        while rclpy.ok():                                  # keep the pose / status topics alive
            rclpy.spin_once(n, timeout_sec=1.0)
    except Failed as e:
        code = 1
        for _ in range(5):
            n.drive(0.0)
        n.say('ALIGN FAILED', f'{e}  Rover stopped, navigation NOT started. Fix it and start again '
              '(or put the rover in the centre facing the Excavation zone and use tag_align:=false)',
              warn=True)
        try:
            while rclpy.ok():
                rclpy.spin_once(n, timeout_sec=1.0)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except RCLError:
            if rclpy.ok():
                raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:                                       # Ctrl+C in the middle of a wait
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            n.drive(0.0)
        n.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
