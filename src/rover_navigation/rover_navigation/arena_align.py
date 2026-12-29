"""
arena_align: the judges may put the rover ANYWHERE in the Starting zone, facing ANY way. It looks for
the ArUco tags on the Starting-zone walls and turns to face the Excavation zone. No compass.
Started by real_nav / sim_nav with tag_align:=true; mapping and Nav2 wait for it.

      side wall     tag 2      tag 3
      corner +-------[2]--------[3]------
            [0]
      end    |   Starting zone      ---> Excavation zone (heading 0)
      wall  [1]

It always stands still, looks (~1 s), and then does ONE of these:

  CASE 1  no tag             turn RIGHT 90 deg, look again (after a full turn: 45 deg further, so it
                             looks between the first directions; after 3 turns it gives up)
  CASE 2  only tag 1         turn RIGHT up to 45 deg to see 0 + 1 (not so far that tag 1 is lost)
          only tag 2         turn RIGHT up to 45 deg to see 2 + 3
          only tag 0 or 3    turn LEFT  up to 45 deg to see 0 + 1 / 2 + 3
          still only one     too near the wall for both in one picture: turn to where the other one
                             must be. Tags seen one after the other count as a pair, too
          other one covered  use the one: the way the paper faces tells the direction (+-4 deg)
  CASE 3  tags 0 + 1         facing the BACK (end wall)     -> turn ~180 deg
  CASE 4  tags 0 + 2         facing the CORNER              -> turn ~135 deg right. On the way it looks
                             once more at 2 + 3, because a wall line is more exact than two papers
  CASE 5  tags 2 + 3         facing the SIDE wall           -> turn ~90 deg right
          3 or 4 tags        contain a wall line: same as case 3 / 5

"~": it measures how it REALLY stands (e.g. 172 instead of 180 deg) from the line between the two
tags and turns exactly that much. The turn is measured three ways: gyro in the ZED, camera odometry
and wheel encoders (the wheels slip, so their scale is learned from the turns before). The gyro is
the most exact one and decides; only if camera AND encoders agree that it failed, the camera does.
Then small corrections until < 2 deg.
  -> "ARENA ALIGNED" in the log + result file. The launch file then starts odometry AT this pose.
If it cannot do it, it stops ("ALIGN FAILED") and navigation does NOT start (it would drive blind).

Tags: config/start_tags.yaml (which wall; the exact distances only matter for the position).
Status: ros2 topic echo /arena_align/status      Window with the camera picture: align_view.
Every run leaves its pictures + a log of the turning in ~/.ros/arena_align/ (last run only).
"""
import glob
import math
import os
import sys
from collections import Counter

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
from rover_navigation import zed_names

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
        self.step = math.radians(g('search_step_deg', 90.0))      # case 1: no tag -> turn right
        self.partner = math.radians(g('partner_step_deg', 45.0))  # case 2: one tag -> turn to its partner
        self.hold = g('hold_time', 2.0)                    # s standing still before the final check
        self.pictures = g('pictures', 8)                   # per look
        self.max_split = math.radians(g('gyro_check_deg', 3.0))   # gyro <-> camera odometry
        self.tol = math.radians(g('heading_tolerance_deg', 2.0))
        # navigation knows the exact heading anyway: a few degrees left over do no harm
        self.accept = math.radians(g('heading_accept_deg', 6.0))
        self.turns = g('search_turns', 3)                  # full turns without any tag before giving up
        self.reset_vo = g('reset_odom_service', '')        # simulation: visual odometry reset
        self.odom_tf = g('odom_tf_frame', '')              # simulation: odometry from TF, which goes
        #                                                    on with the wheels if the camera is lost
        self.result = os.path.expanduser(g('result_file', RESULT))
        self.img = self.info = self.odom = None
        self.gyro_yaw, self.gyro_rate, self.gyro_t, self.gyro_rx = 0.0, 0.0, None, None
        self.R_imu = None
        self.use_gyro = False                              # decided once, at the start
        self.enc_yaw, self.enc_last = 0.0, None            # heading from the wheel encoders
        self.found = {}                                    # what the looks said about the direction
        self.spots = {}                                    # where each tag is (turning frame)
        self.fix = None                                    # position at the best look
        self.slip = None                                   # real turn / encoder turn (learned)
        self.odom_bad = False                              # gyro says the odometry was wrong
        self.gaps = {}                                     # measured distances between tags
        self.coast = 0.2                                   # s it goes on turning after 'stop' (learned)
        self.bad_pics = 0
        self.t_start, self.n_pic = None, 0
        os.makedirs(DEBUG_DIR, exist_ok=True)
        for old in glob.glob(os.path.join(DEBUG_DIR, 'look_*.jpg')):
            os.remove(old)                                 # pictures of the previous run
        self.log = open(os.path.join(DEBUG_DIR, 'turning.csv'), 'w')
        self.log.write('time_s,command_rad_s,measured_rad_s,heading_deg,encoder_deg\n')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd = self.create_publisher(TwistStamped, g('cmd_topic', '/diff_drive_controller/cmd_vel'), 10)
        self.status = self.create_publisher(String, '/arena_align/status', latched)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, '/arena_align/pose', latched)
        newest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        self.create_subscription(Image, g('image_topic', zed_names.rgb_image()),
                                 lambda m: setattr(self, 'img', m), newest)
        self.create_subscription(CameraInfo, g('camera_info_topic', zed_names.rgb_info()),
                                 lambda m: setattr(self, 'info', m), newest)
        self.create_subscription(Odometry, g('odom_topic', '/zed/zed_node/odom'),
                                 self.on_odom, qos_profile_sensor_data)
        wheels = g('wheel_odom_topic', '')
        if wheels:
            self.create_subscription(Odometry, wheels, self.on_wheels, qos_profile_sensor_data)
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

    def on_wheels(self, m):
        q = m.pose.pose.orientation
        y = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.enc_last is not None:
            self.enc_yaw += wrap(y - self.enc_last)
        self.enc_last = y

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
        """Heading used for turning (any zero): the gyro if there is one, else the odometry."""
        return self.gyro_yaw if self.use_gyro else yaw_of(self.odom_base())

    def odom_age(self):
        if self.odom_tf:
            return self.now() - sec(self.tf.lookup_transform(self.odom_tf, self.base, Time()).header.stamp)
        return self.now() - sec(self.odom.header.stamp)

    def fresh(self):
        """The heading must be alive, or the rover would turn without knowing how far: stand still
        until it is back. -> True if it had to wait."""
        ok = (lambda: self.now() - self.gyro_rx < 0.5) if self.use_gyro else (lambda: self.odom_age() < 1.0)
        if ok():
            return False
        self.say('WAIT', 'the camera paused - standing still until it is back', warn=True)
        end = self.now() + 15.0
        while not ok():
            self.tick()
            if self.now() > end:
                raise Failed('the camera stopped (ZED unplugged?)')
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

    def look_here(self):
        """Standing still: ~8 sharp pictures -> the answer most of them agree on (TagSolver.view),
        or None = no tag."""
        t0, n, views, clear = self.now(), 0, [], None
        while n < self.pictures:
            self.tick()
            if self.now() - t0 > 5.0 and not self.bad_pics and n == 0:
                raise Failed('no camera picture for 5 s: is the ZED still plugged in (USB 3)?')
            if n and self.now() - t0 > 4.0:
                break
            m, seen = self.look(after=t0)
            if m is None:
                continue
            n += 1
            clear = self.last_gray if clear is None else clear
            K = np.array(self.info.k, float).reshape(3, 3)
            D = np.array(self.info.d, float) if len(self.info.d) else np.zeros(5)
            self.half_view = math.atan(min(K[0, 2], m.width - K[0, 2]) / K[0, 0])
            v = self.solver.view(seen, K, D, self.frame(m.header.frame_id)) if seen else None
            if v:
                views.append(v)
                if len(v['tags']) >= max(len(w['tags']) for w in views):
                    clear = self.last_gray
        # the same tags in at least 3 pictures; of these the most exact kind of answer
        count = Counter((tuple(v['tags']), v['how']) for v in views)
        sure = [k for k, c in count.items() if c >= min(3, n)]
        out = None
        if sure:
            sigma = {k: min(v['sigma'] for v in views if (tuple(v['tags']), v['how']) == k) for k in sure}
            key = min(sure, key=lambda k: sigma[k])
            same = [v for v in views if (tuple(v['tags']), v['how']) == key]
            y0 = same[0]['yaw']
            off = [wrap(v['yaw'] - y0) for v in same]
            out = dict(same[0], yaw=wrap(y0 + float(np.median(off))),
                       x=float(np.median([v['x'] for v in same])), y=float(np.median([v['y'] for v in same])),
                       sigma=math.hypot(sigma[key], float(np.std(off))),
                       bearing={i: float(np.median([v['bearing'][i] for v in same])) for i in key[0]},
                       spot={i: np.median([v['spot'][i] for v in same], axis=0) for i in key[0]},
                       gap={g: float(np.median([v['gap'][g] for v in same])) for g in same[0]['gap']})
            self.gaps.update(out['gap'])
        if clear is not None and self.n_pic < 60:          # for finding out what went wrong
            self.n_pic += 1
            cv2.imwrite(os.path.join(DEBUG_DIR, f'look_{self.n_pic:02d}_tags_'
                                     f'{"-".join(map(str, out["tags"])) if out else "none"}.jpg'), clear)
        return out

    # ---- turning ---------------------------------------------------------------------------
    def turn_by(self, angle):
        """One firm turn (rad, + = left), then stand still. The Arduino builds up motor power only
        slowly when the wheels are held by the floor, so a gentle command stalls: start firm, push
        harder until it moves, and stop early by what it is known to coast. -> angle really turned"""
        way, left = math.copysign(1.0, angle), abs(angle)
        self.fresh()
        last, t0 = self.heading(), self.now()
        told, moved, rate, still, cmd = t0, 0.0, 0.0, t0, 0.0
        stuck, enc0 = 0, self.enc_yaw
        cam_a, gyro_a, enc_a = yaw_of(self.odom_base()), self.gyro_yaw, self.enc_yaw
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
            rate = way * self.gyro_rate if self.use_gyro else rate + min(1.0, dt / 0.15) * (step / dt - rate)
            self.write_log(way * cmd, way * rate, h)
            if rate > 0.15:
                still = now
            if now - still > 5.0:
                stuck += 1
                spin = abs(self.enc_yaw - enc0) > math.radians(20)
                why = 'the wheels spin but the rover does not turn (slipping / held by something?)' if spin \
                    else 'the wheels do not turn (battery? motor switch / E-stop? Arduino USB?)'
                if stuck >= 4:
                    raise Failed('the rover does not turn: ' + why)
                self.say('WAIT', f'{why} - trying again in 3 s ({stuck} of 3)', warn=True)
                self.stand(3.0)
                last, told, enc0, rate = self.heading(), self.now(), self.enc_yaw, 0.0
                t0, still = t0 + told - now, told
                continue
            if rate < -0.3 and moved < -math.radians(20):
                raise Failed('the rover turns the WRONG WAY: left and right are swapped (rover_base.yaml '
                             'swap_sides / invert_drive)')
            if now - t0 > 45.0:
                raise Failed('turning takes far too long (battery low? wheel stuck?)')
        at_stop, rate_stop, end = moved, rate, self.now() + 0.6
        while self.now() < end:
            self.tick()
            h = self.heading()
            moved, last = moved + way * wrap(h - last), h
            self.write_log(0.0, self.gyro_rate if self.use_gyro else 0.0, h)
        if rate_stop > 0.3:
            self.coast += 0.5 * (min(0.6, max(0.03, (moved - at_stop) / rate_stop)) - self.coast)
        g, e = self.gyro_yaw - gyro_a, self.enc_yaw - enc_a
        if self.use_gyro and abs(e) > math.radians(20) and abs(g) > math.radians(20) \
                and abs(wrap(yaw_of(self.odom_base()) - cam_a - g)) < self.max_split:
            self.slip = g / e                              # gyro and camera agree: scale of the encoders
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
        self.log.write(f'{t - self.t_start:.2f},{cmd:.2f},{rate:.2f},{math.degrees(h):.1f},'
                       f'{math.degrees(self.enc_yaw):.1f}\n')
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
                    self.stand(0.5)
                    self.use_gyro = self.gyro_ok()
                    return None
                except Exception as e:                     # noqa: BLE001
                    miss = [f'camera position on the rover ({e})']
            if self.now() - t0 > 10 * (told + 1):
                told += 1
                self.say('WAIT', 'still no ' + ', '.join(miss), warn=True)

    def remember(self, v):
        """Direction found by one look, as (heading in the arena) - (heading used for turning).
        Different looks are combined; a wall line counts far more than the way a paper faces."""
        self.found[v['how'], tuple(v['tags'])] = (wrap(v['yaw'] - self.heading()), v['sigma'])
        # two tags of one wall seen one after the other (too near to see both at once) give the wall
        # line as well: keep where each tag is, the rover's turn + slide in between are measured
        o, h = self.odom_base(), self.heading()
        here = rot(h - yaw_of(o[:3, :3]))[:2, :2] @ o[:2, 3]
        for i, p in v['spot'].items():
            self.spots[i] = here + rot(h)[:2, :2] @ p
        for i, j in ((0, 1), (2, 3)):
            if i in self.spots and j in self.spots and not {i, j} <= set(v['tags']):
                d, w = self.spots[j] - self.spots[i], self.solver.tags[j][:2, 3] - self.solver.tags[i][:2, 3]
                gap = float(np.hypot(*d))
                if 0.6 < gap / float(np.hypot(*w)) < 1.5:  # else: the odometry jumped in between
                    a = wrap(math.atan2(w[1], w[0]) - math.atan2(d[1], d[0]))
                    if abs(wrap(a - self.found[v['how'], tuple(v['tags'])][0])) < math.radians(15):
                        self.found['wall line', (i, j)] = (a, max(math.radians(1.2), 0.03 / gap))
        if self.fix is None or v['sigma'] <= self.fix[0]:
            self.fix = (v['sigma'], v['x'], v['y'], self.odom_base(), self.heading())

    def offset(self):
        """-> arena heading - turning heading, how sure (rad)"""
        exact = {k: f for k, f in self.found.items() if f[1] < math.radians(2.0)}
        use = list((exact or self.found).values())
        ref = min(use, key=lambda f: f[1])[0]
        w = [1 / f[1] ** 2 for f in use]
        o = sum(a * wrap(f[0] - ref) for a, f in zip(w, use)) / sum(w)
        return wrap(ref + o), 1 / math.sqrt(sum(w))

    def exact(self):
        return bool(self.found) and self.offset()[1] < math.radians(2.0)

    def find(self):
        """Look, decide, turn - the cases at the top of this file - until the direction is known."""
        partner = {0: +1, 1: -1, 2: -1, 3: +1}             # + = left: where the other tag of its wall is
        empty, helped, step = 0, 0, round(math.degrees(self.step))
        per_turn = max(1, round(2 * math.pi / self.step))
        while True:
            v = self.look_here()
            if v is None:
                if self.found:                             # had one tag, lost it on the way to its partner
                    self.say('CASE 2', 'the second tag is not visible - using what it saw before')
                    return
                empty += 1
                if empty > self.turns * per_turn:
                    raise Failed(f'no start tag seen in {self.turns} full turns. Are tags 0-3 on the walls, not '
                                 'covered (people standing in front?), no glare? What the camera saw: '
                                 '~/.ros/arena_align/')
                extra = empty % per_turn == 0              # full circle: look between the old directions
                self.say('CASE 1', f'no tag in view -> turning {step + (45 if extra else 0)} deg to the right')
                self.turn_by(-self.step - (math.radians(45) if extra else 0.0))
                continue
            self.remember(v)
            tags, deg = v['tags'], math.degrees(v['yaw'])
            sees = f'sees tag {" + ".join(map(str, tags))}'
            if v['how'] == 'wall line':
                n, side = (3, 'BACK (end wall)') if {0, 1} <= set(tags) else (5, 'SIDE wall')
                self.say(f'CASE {n}', f'{sees} = facing the {side}, heading {deg:.0f} deg')
                return
            if self.exact() and v['how'] == 'paper':       # both tags of a wall, one after the other
                off = math.degrees(wrap(self.heading() + self.offset()[0]))
                self.say('CASE 2', f'{sees}, and the second tag of that wall before -> heading {off:.0f} deg')
                return
            if len(tags) == 1 and v['how'] == 'paper':
                i = tags[0]
                way, b, other = partner[i], v['bearing'][i], {0: 1, 1: 0, 2: 3, 3: 2}[i]
                # first try: 45 deg, but the tag must stay ~10 deg inside the picture
                turn = min(self.partner, self.half_view - math.radians(10.0) + way * b)
                if helped == 0 and turn > math.radians(8.0):
                    helped = 1
                    self.say('CASE 2', f'{sees} only -> turning {math.degrees(turn):.0f} deg to the '
                             f'{"left" if way > 0 else "right"} to see tag {other} of the same wall')
                    self.turn_by(way * turn)
                    continue
                # second try (near a wall both do not fit in one picture): turn to where the other
                # one must be; this one is remembered
                turn = self.aim(v, other)
                if helped < 2 and math.radians(8.0) < abs(turn) < math.radians(120.0):
                    helped = 2
                    self.say('CASE 2', f'{sees} only -> turning {abs(math.degrees(turn)):.0f} deg to the '
                             f'{"left" if turn > 0 else "right"}, where tag {other} must be')
                    self.turn_by(turn)
                    continue
                self.say('CASE 2', f'{sees} only, tag {other} is not visible -> using this one, heading {deg:.0f} deg')
                self.look_at_side_wall(v)
                return
            self.say('CASE 4', f'{sees} = facing the CORNER, heading {deg:.0f} deg')
            self.look_at_side_wall(v)
            return

    def aim(self, v, i):
        """How far to turn (rad, + = left) to look straight at tag i, seen from the place in v."""
        T = self.solver.tags[i]
        return wrap(math.atan2(T[1, 3] - v['y'], T[0, 3] - v['x']) - v['yaw'])

    def look_at_side_wall(self, v):
        """Direction known only from the way papers face, and tags 2 + 3 are on the way to the
        Excavation zone: look at them, they lie on one wall = exact direction."""
        for both in (True, False):                         # both at once; not possible -> tag 3 alone
            if self.exact() or 3 in self.spots:
                return
            a, b = self.aim(v, 2), self.aim(v, 3)
            turn = wrap(b + wrap(a - b) / 2) if both else b
            if not -math.radians(150) < turn < -math.radians(5) or (
                    both and abs(wrap(a - b)) > 2 * self.half_view - math.radians(28)):
                continue                                   # not on the way / too near to see both
            self.say('LOOK', f'turning {-math.degrees(turn):.0f} deg to the right, then a look at '
                     f'{"tags 2 + 3" if both else "tag 3"} for the exact direction')
            self.turn_by(turn)
            w = self.look_here()
            if w:
                self.remember(w)
                v = w
                self.say('LOOK', f'sees tag {" + ".join(map(str, w["tags"]))}, heading '
                         f'{math.degrees(wrap(self.heading() + self.offset()[0])):.0f} deg')
            else:
                return

    def align(self):
        """Turn to the Excavation zone (heading 0). -> x, y, yaw in the arena."""
        off, sure = self.offset()
        yaw = wrap(self.heading() + off)
        start = self.heading(), yaw_of(self.odom_base()), self.enc_yaw
        self.say('TURN', f'{abs(math.degrees(yaw)):.0f} deg to the {"right" if yaw > 0 else "left"} to face the '
                 f'Excavation zone (direction known to +-{math.degrees(sure):.0f} deg)')
        for _ in range(4):
            yaw = wrap(self.heading() + off)
            if abs(yaw) <= self.tol:
                break
            self.turn_by(-yaw)
            self.stand(0.4)
        end = self.now() + 15.0                            # the odometry is needed from here on
        while self.odom_age() > 0.5:
            self.tick()
            if self.now() > end:
                raise Failed('the camera odometry stopped (picture covered / too dark?)')
        self.stand(self.hold)
        # three independent measurements of the same turn
        gyro = self.heading() - start[0]
        cam = gyro + wrap(yaw_of(self.odom_base()) - start[1] - gyro)
        enc = self.enc_yaw - start[2]
        yaw = wrap(self.heading() + off)
        self.say('CHECK', f'turned {math.degrees(gyro):.0f} deg (gyro), {math.degrees(cam):.0f} deg (camera)'
                 + (f', {math.degrees(enc):.0f} deg (wheel encoders, they slip)' if self.enc_last is not None else ''))
        if self.use_gyro and abs(cam - gyro) > self.max_split:
            right, self.odom_bad = 'gyro', True
            # the encoders slip (~10 % unsure): they can only show that the gyro failed completely
            e = enc * self.slip if self.slip else None
            if e and abs(gyro - e) > max(math.radians(20), 0.3 * abs(e)) and abs(cam - e) < 0.15 * abs(e):
                right, yaw = 'camera', wrap(yaw + cam - gyro)
            self.say('CHECK', f'gyro and camera differ by {abs(math.degrees(cam - gyro)):.0f} deg - '
                     f'using the {right}', warn=True)
            if abs(yaw) > self.tol:                        # correct it
                self.turn_by(-yaw)
                self.stand(0.5)
                yaw = wrap(yaw + self.heading() - start[0] - gyro)
        if abs(yaw) > self.accept:
            raise Failed(f'heading is still {math.degrees(yaw):.1f} deg off')
        return (*self.position(), yaw)

    def position(self):
        """Where the best look put it + how far it slid sideways since (camera odometry)."""
        _, x, y, then, h = self.fix
        now = self.odom_base()
        slid = float(np.hypot(*(now[:2, 3] - then[:2, 3])))
        if slid < 0.6 and not self.odom_bad:
            d = rot(h + self.offset()[0] - yaw_of(then[:3, :3]))[:2, :2] @ (now[:2, 3] - then[:2, 3])
            x, y = x + float(d[0]), y + float(d[1])
        z, m = self.solver.zone, 0.25                      # it cannot be nearer to a wall than this
        cx, cy = min(max(x, z[0] + m), z[1] - m), min(max(y, z[2] + m), z[3] - m)
        if math.hypot(cx - x, cy - y) > 0.15:
            self.say('CHECK', f'position x {x:.2f} y {y:.2f} is not inside the Starting zone (tags at other '
                     'places than start_tags.yaml says?) - using the nearest place inside', warn=True)
        for (i, j), g in sorted(self.gaps.items()):
            want = float(np.linalg.norm(self.solver.tags[i][:3, 3] - self.solver.tags[j][:3, 3]))
            if abs(g - want) > 0.05:
                self.say('CHECK', f'tags {i} and {j} are {g:.2f} m apart, start_tags.yaml says {want:.2f} m: the '
                         'direction is fine, the position on the map can be off by that much', warn=True)
        return cx, cy

    def finish(self, x, y, yaw):
        """Result in arena metres -> 'map' frame, for the launch file."""
        self.T = matrix(rot(yaw), (x, y, 0.0)) @ np.linalg.inv(self.odom_base())   # arena <- odometry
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
        n.find()
        pose = n.align()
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
