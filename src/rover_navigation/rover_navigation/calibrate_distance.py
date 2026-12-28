"""
calibrate_distance: makes the distance in RViz match the REAL distance (checked with a TAPE).

PROBLEM: RViz shows the rover drove 9 m, but on the floor it really drove less (or more).
WHY: the rover's position = WHEEL ENCODERS + ZED CAMERA (fused by the EKF) + RTAB-Map. The encoder
distance uses the datasheet counts per wheel turn x the wheel size, and wheels slip on sand, so it
is never exactly right - and a small error grows over the 9 m arena.

    Terminal 1:  ros2 launch rover_navigation real_nav.launch.py        (WITHOUT mission:=true)
    Terminal 2:  ros2 run rover_navigation calibrate_distance            (drives 4 m forward)
                 ros2 run rover_navigation calibrate_distance -4         (4 m BACKWARD = back to
                                                                          where it started)
                 ros2 run rover_navigation calibrate_distance 6          (6 m: more accurate)

1. Rover on the arena floor, (distance + 1 m) of EMPTY floor in front of it.
2. Stick a tape mark on the floor under one point of the rover (e.g. the centre of the front-left
   wheel). Press Enter: the rover drives STRAIGHT by itself (0.25 m/s) and stops when RViz says
   it has driven the distance.
3. Stick a 2nd mark under the SAME point, measure mark to mark with the tape, type it in.
4. It shows what RViz, the wheels and the camera said, and FIXES it:
     wheels -> rover_base distance_scale: changed NOW and saved in ~/rover_maps/wheel_scale.yaml
               (real_nav starts with it every time; the automatic camera correction then only
               checks, the tape measurement wins)
     camera -> if the camera's distance is ALSO wrong (more than 5 %), real_nav uses the camera
               only for TURNING (not distance) from its next start
5. Run it again (e.g. -4 drives back). "RViz is RIGHT" = calibration done.
Ctrl+C at any time = the rover stops.
"""
import math
import os
import signal
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParamMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Int64
from tf2_ros import Buffer, TransformListener

from rover_navigation.wheel_scale import SCALE_FILE, yaw_of

SPEED = 0.25          # m/s: the navigation driving speed
ACCEL = 0.25          # m/s^2: gentle start (less wheel spin)
CAMERA_TOL = 5.0      # %: camera distance closer than this to the tape = camera OK
DONE_TOL = 3.0        # %: RViz closer than this to the tape = calibrated
WHEEL_TOL = 2.0       # %: wheel error worth correcting
NAMES = {'rviz': 'RViz (what you see)', 'fused': 'wheels + camera (EKF)',
         'wheels': 'wheel encoders', 'camera': 'ZED camera'}


class Recorder(Node):
    def __init__(self):
        super().__init__('calibrate_distance')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.base = g('rover_base_node', '/rover_base')
        self.lock = threading.Lock()
        self.pose = {}                       # source -> (x, y, yaw, monotonic time)
        self.ticks = [None, None]            # raw encoder counts (left, right)
        for name, topic, qos in (('wheels', g('wheel_odom_topic', '/wheel/odom'), 20),
                                 ('fused', g('fused_odom_topic', '/diff_drive_controller/odom'),
                                  20),
                                 ('camera', g('camera_odom_topic', '/zed/zed_node/odom'),
                                  qos_profile_sensor_data)):
            self.create_subscription(Odometry, topic,
                                     lambda m, n=name: self.on_odom(n, m), qos)
        self.create_subscription(Int64, 'encoders/left/ticks',
                                 lambda m: self.on_tick(0, m), 50)
        self.create_subscription(Int64, 'encoders/right/ticks',
                                 lambda m: self.on_tick(1, m), 50)
        self.map_frame = g('map_frame', 'map')
        self.base_frame = g('base_frame', 'base_footprint')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(TwistStamped, g('cmd_topic',
                                                         '/diff_drive_controller/cmd_vel'), 10)
        self.get_cli = self.create_client(GetParameters, self.base + '/get_parameters')
        self.set_cli = self.create_client(SetParameters, self.base + '/set_parameters')

    # ---------------- inputs ----------------
    def on_odom(self, name, m):
        p = m.pose.pose
        with self.lock:
            self.pose[name] = (p.position.x, p.position.y, yaw_of(p.orientation),
                               time.monotonic())

    def on_tick(self, i, m):
        with self.lock:
            self.ticks[i] = m.data

    def get(self, name):
        """(x, y, yaw) of a source, None if it is not there / not updating."""
        if name == 'rviz':
            try:
                t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
            except Exception:
                return None
            age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
            if age > 1.5:                            # not updating (real_nav stopped?)
                return None
            tr = t.transform.translation
            return (tr.x, tr.y, yaw_of(t.transform.rotation))
        with self.lock:
            v = self.pose.get(name)
        if v is None or time.monotonic() - v[3] > 1.0:
            return None
        return v[:3]

    def get_ticks(self):
        with self.lock:
            return None if None in self.ticks else tuple(self.ticks)

    # ---------------- outputs ----------------
    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd.publish(m)

    def stop(self):
        for _ in range(6):
            self.send(0.0, 0.0)
            time.sleep(0.05)

    def call(self, cli, req, timeout=3.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def base_params(self):
        """rover_base's encoder settings + distance scale, None if rover_base is not running."""
        names = ['distance_scale', 'counts_per_wheel_rev', 'counts_per_motor_rev', 'gear_ratio',
                 'wheel_radius']
        req = GetParameters.Request()
        req.names = names
        r = self.call(self.get_cli, req)
        if r is None or len(r.values) != len(names):
            return None
        v = dict(zip(names, (x.double_value for x in r.values)))
        cpr = v['counts_per_wheel_rev'] if v['counts_per_wheel_rev'] > 0 else \
            v['counts_per_motor_rev'] * v['gear_ratio']
        return {'scale': v['distance_scale'], 'cpr': cpr, 'radius': v['wheel_radius']}

    def set_scale(self, s):
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name='distance_scale', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(s)))]
        r = self.call(self.set_cli, req)
        return bool(r is not None and r.results and r.results[0].successful)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def read_saved():
    try:
        with open(SCALE_FILE) as f:
            return yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return {}


def save(scale, cpr, radius, metres, camera_ok, camera_err):
    os.makedirs(os.path.dirname(SCALE_FILE), exist_ok=True)
    tmp = SCALE_FILE + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# encoder distance x distance_scale = real distance.\n'
                '# measured_by tape = calibrate_distance (tape measure): real_nav uses it as is,\n'
                '# the automatic camera correction (wheel_scale) then only checks.\n'
                '# camera_distance false = real_nav uses the camera only for turning.\n'
                '# Delete this file to start again from 1.0.\n')
        yaml.safe_dump({'distance_scale': round(float(scale), 4),
                        'counts_per_wheel_rev': round(float(cpr), 2),
                        'wheel_radius': float(radius),
                        'measured_over_m': round(float(metres), 2),
                        'measured': time.strftime('%Y-%m-%d %H:%M'),
                        'measured_by': 'tape',
                        'camera_distance': bool(camera_ok),
                        'camera_error_pct': None if camera_err is None
                        else round(float(camera_err), 1)}, f, sort_keys=False)
    os.replace(tmp, SCALE_FILE)


def ask_metres(prompt):
    while True:
        s = input(prompt).strip().lower().replace(',', '.')
        cm = s.endswith('cm')
        s = s.replace('cm', '').replace('m', '').strip()
        try:
            v = float(s)
        except ValueError:
            print('   please type a number, e.g. 3.85')
            continue
        if cm or v > 20:                      # 385 -> 3.85 m
            v /= 100.0
            print(f'   = {v:.2f} m')
        if v <= 0.05:
            print('   that is too small - type the distance in metres, e.g. 3.85')
            continue
        return v


def pct(shown, real):
    return (shown / real - 1.0) * 100.0


def run(n, target):
    fwd = 1.0 if target > 0 else -1.0
    goal = abs(target)
    time.sleep(2.0)                                   # subscriptions + TF fill up
    if n.count_publishers('/clock') > 0:              # simulation: TF in simulation time
        n.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        time.sleep(2.0)

    print('looking for the rover position (wheels, camera, RViz) ...', flush=True)
    t_end = time.monotonic() + 10.0                   # a busy laptop needs a few s to find all
    while True:
        have = {s: n.get(s) is not None for s in ('rviz', 'fused', 'wheels', 'camera')}
        if all(have.values()) or time.monotonic() > t_end:
            break
        time.sleep(0.2)
    if not (have['wheels'] or have['fused']):
        print('\nNo rover position found (/wheel/odom, /diff_drive_controller/odom).\n'
              'Start the rover first, in another terminal:\n'
              '    ros2 launch rover_navigation real_nav.launch.py\n'
              'wait for "READY", then run this again.')
        return
    ref = next(s for s in ('rviz', 'fused', 'wheels') if have[s])
    head = 'fused' if have['fused'] else 'wheels'     # heading from the gyro (EKF) if there
    bp = n.base_params()
    print('\n================ DISTANCE CALIBRATION (tape measure) ================')
    print('found: ' + ', '.join(f'{NAMES[s]} {"yes" if have[s] else "NO"}'
                                for s in ('rviz', 'wheels', 'camera')))
    if ref != 'rviz':
        print(f'(no TF {n.map_frame} -> {n.base_frame}: stopping by the {NAMES[ref]} instead)')
    if bp is None:
        print('rover_base not found: the numbers are shown, but nothing can be corrected.')
    else:
        print(f'rover_base now: {bp["cpr"]:.1f} counts per wheel turn, wheel radius '
              f'{bp["radius"]:.3f} m, distance scale {bp["scale"]:.3f}')
    print(f'\nThe rover will drive {goal:.2f} m {"FORWARD" if fwd > 0 else "BACKWARD"} by itself, '
          f'straight, at {SPEED} m/s.')
    print(f' 1. Make sure {goal + 1:.0f} m of floor {"in front of" if fwd > 0 else "behind"} '
          'the rover is EMPTY (and no Nav2 goal / mission is running).')
    print(' 2. Stick a tape mark on the floor exactly under ONE point of the rover\n'
          '    (easy: the centre of the front-left wheel, where it touches the floor).')
    input(' 3. Press Enter to start  (Ctrl+C = stop at any time) ')

    start = {s: n.get(s) for s in NAMES}
    t0 = n.get_ticks()
    if start[ref] is None or start[head] is None:
        print('Lost the rover position - is real_nav still running?')
        return
    yaw0 = start[head][2]
    odo = 'wheels' if start['wheels'] else 'fused'   # 'is it moving at all' check
    print('driving ...  (Ctrl+C = stop)')
    t_start = time.monotonic()
    t_limit = goal / SPEED * 2.0 + 10.0
    v = 0.0
    last_print = 0.0
    why = None
    while True:
        now = time.monotonic()
        cur = n.get(ref)
        hd = n.get(head)
        if cur is None or hd is None:
            why = 'lost the rover position (real_nav stopped?)'
            break
        done = dist(start[ref], cur)
        if done >= goal:
            break
        wh = n.get(odo)
        moved = dist(start[odo], wh) if wh else 0.0
        if now - t_start > 6.0 and moved < 0.05:
            why = ('the rover is NOT moving: battery switched on? Arduino connected? '
                   '(real_nav terminal)')
            break
        if ref != 'wheels' and moved > 1.6 * goal + 0.5:
            why = 'the wheels went much further than RViz - RViz position frozen?'
            break
        if now - t_start > t_limit:
            why = 'took too long (wheels stuck / slipping?)'
            break
        # gentle start, slow down for the last 30 cm, keep the start heading
        v = min(v + ACCEL * 0.05, SPEED, max(0.08, (goal - done) * 0.8))
        err = wrap(hd[2] - yaw0)
        w = max(-0.3, min(0.3, -1.5 * err))
        n.send(fwd * v, w)
        if now - last_print > 0.5:
            last_print = now
            parts = [f'{NAMES[s].split(" (")[0]} {dist(start[s], n.get(s)):.2f} m'
                     for s in ('rviz', 'wheels', 'camera') if start[s] and n.get(s)]
            print('   ' + '   '.join(parts), flush=True)
        time.sleep(0.05)
    n.stop()
    if why:
        print(f'\nSTOPPED: {why}')
        return
    time.sleep(2.0)                                  # stand still, positions settle
    end = {s: n.get(s) for s in NAMES}
    t1 = n.get_ticks()
    shown = {s: dist(start[s], end[s]) for s in NAMES if start[s] and end[s]}
    if bp and t0 and t1:                             # raw encoder distance (no scale)
        raw = (abs(t1[0] - t0[0]) + abs(t1[1] - t0[1])) / 2.0 / bp['cpr'] * \
            2.0 * math.pi * bp['radius']
    elif bp and 'wheels' in shown:
        raw = shown['wheels'] / bp['scale']
    else:
        raw = None

    print('\nThe rover has stopped.')
    print(' 4. Stick a 2nd tape mark under the SAME point of the rover.')
    print(' 5. Measure from the 1st mark to the 2nd mark with the tape measure.')
    real = ask_metres('Type the REAL distance in metres (e.g. 3.85) and press Enter: ')

    print(f'\n{"":24s}{"said":>9s}{"real":>9s}{"error":>10s}')
    for s in ('rviz', 'fused', 'wheels', 'camera'):
        if s in shown:
            e = pct(shown[s], real)
            print(f'  {NAMES[s]:22s}{shown[s]:7.2f} m{real:7.2f} m{e:+9.1f} %')
    rv = shown.get(ref)
    if rv is None:
        print('Lost the rover position at the end - is real_nav still running?')
        return
    rv_err = pct(rv, real)
    if abs(rv_err) <= DONE_TOL:
        print(f'\n==> RViz is RIGHT (only {abs(rv_err):.1f} % off). Distance calibration DONE.')
    else:
        print(f'\n==> RViz shows {abs(rv_err):.0f} % {"MORE" if rv_err > 0 else "LESS"} than the '
              f'rover really drove ({rv:.2f} m shown, {real:.2f} m real).')

    # ---- camera: is its distance right? ----
    saved = read_saved()
    cam_ok = bool(saved.get('camera_distance', True)) if saved.get('measured_by') == 'tape' \
        else True
    cam_err = None
    if 'camera' in shown:
        cam_err = pct(shown['camera'], real)
        if shown['camera'] < 0.5 * real:
            print(f'\nCAMERA: it measured only {shown["camera"]:.2f} m - it lost track during the '
                  'drive (blank floor / bad light?). Camera not judged this time.')
            cam_err = None
        elif abs(cam_err) <= CAMERA_TOL:
            cam_ok = True
            print(f'\nCAMERA: right ({abs(cam_err):.1f} % off) - it keeps correcting the distance.')
        else:
            print(f'\nCAMERA: its distance is {abs(cam_err):.0f} % off -> '
                  + ('real_nav already uses the camera only for TURNING' if not cam_ok else
                     'from the NEXT start, real_nav uses the camera only for TURNING')
                  + ';\n        the distance comes from the tape-calibrated wheels.')
            cam_ok = False

    # ---- wheels: new distance scale ----
    if bp is None or raw is None or raw < 0.2:
        print('\nWHEELS: no encoder data from rover_base - nothing corrected.')
        return
    new = real / raw
    if not 0.5 <= new <= 1.5:
        print(f'\nWHEELS: the encoders counted {raw:.2f} m for {real:.2f} m real - too different '
              '(wheels spinning / encoder unplugged / typo?). Nothing changed; check and run '
              'again.')
        return
    wheel_err = pct(raw * bp['scale'], real)
    if abs(wheel_err) > WHEEL_TOL or not saved.get('measured_by') == 'tape':
        applied = n.set_scale(new)
        print(f'\nWHEELS: encoders counted {abs(wheel_err):.0f} % too '
              f'{"far" if wheel_err > 0 else "short"} -> distance scale {bp["scale"]:.3f} -> '
              f'{new:.3f}' + ('  (applied NOW)' if applied else '  (rover_base did not accept '
                              'it - applied at the next start)'))
        scale = new
    else:
        print(f'\nWHEELS: right ({abs(wheel_err):.1f} % off) - distance scale '
              f'{bp["scale"]:.3f} kept.')
        scale = bp['scale']
    save(scale, bp['cpr'], bp['radius'], real, cam_ok, cam_err)
    print(f'Saved in {SCALE_FILE} - real_nav starts with it every time.')
    # what the running real_nav uses: the file as it was before this test (no file = camera on)
    cam_before = bool(saved.get('camera_distance', True)) if saved.get('measured_by') == 'tape' \
        else True
    if cam_ok != cam_before:
        print('\n!! Restart real_nav (Ctrl+C in its terminal, start it again) so the camera '
              'setting is used.')
    if abs(rv_err) > DONE_TOL:
        print('\nNEXT: run the test again to check it, e.g. back to the start:\n'
              f'    ros2 run rover_navigation calibrate_distance {-target:g}\n'
              'Done when it says "RViz is RIGHT".')
    print('Other laptop? copy the file into the repo:  cp ~/rover_maps/wheel_scale.yaml '
          '~/rover_ws/calibration/')


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    target = 4.0
    if args:
        try:
            target = float(args[0])
        except ValueError:
            print(__doc__)
            return
    if not 1.0 <= abs(target) <= 8.5:
        print('distance must be 1 .. 8.5 m (or -1 .. -8.5 m = backward), e.g. 4')
        return
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    n = Recorder()
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()

    def on_sigint(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sigint)
    try:
        run(n, target)
    except (KeyboardInterrupt, EOFError):
        print('\nStopped.')
    finally:
        n.stop()
        ex.shutdown(timeout_sec=1.0)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
