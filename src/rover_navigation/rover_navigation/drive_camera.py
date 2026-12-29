"""
drive_camera: BACKUP manual driving - the ZED camera picture in a window + keyboard driving
              + the LINEAR ACTUATOR by hand.

    ros2 launch rover_navigation manual_drive.launch.py      # Arduino + ZED + this window (no Nav2)
    ros2 run rover_navigation drive_camera                   # only the window (real_nav running,
                                                             # NO mission: drive by hand + map)

Click into the window, then HOLD a key - the rover stops when you let go:
    Up    / W     forward               Left  / A     spin left
    Down  / S     backward              Right / D     spin right
    Up + Left ... curve                 Space         stop
    + / -         faster / slower       (or the two sliders under the picture)
Linear actuator (PRESS once - it then moves by itself, the whole 50 s + 2 s, like
`ros2 run rover_navigation actuator extend`):
    E             extend (fully out)    R             retract (fully in)
    X             stop the actuator     (or the buttons under the picture)
    Space / red STOP button = stop EVERYTHING (wheels + actuator)
Its position (estimate, 0 % = in, 100 % = out) is shown on the picture.

Safety: the rover stops when you let go of the keys, when you click outside the window, when the
window is closed, and anyway 0.5 s after the last command (rover_base). Closing the window also
stops a moving actuator. The camera only looks FORWARD - reverse slowly.
Do NOT use it while mission:=true runs (the mission moves the actuator itself).
"""
import signal
import time

import cv2
import numpy as np
import rclpy
import tkinter as tk
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
from rover_navigation import zed_names

MAX_SPEED, MAX_TURN = 0.74, 2.8          # m/s, rad/s = motors flat out (set_speed.py)
KEYS = {'Up': 'fwd', 'w': 'fwd', 'W': 'fwd', 'Down': 'back', 's': 'back', 'S': 'back',
        'Left': 'left', 'a': 'left', 'A': 'left', 'Right': 'right', 'd': 'right', 'D': 'right'}
ACT_KEYS = {'e': 'extend', 'E': 'extend', 'r': 'retract', 'R': 'retract', 'x': 'stop', 'X': 'stop'}
FULL_MOVE = 52.0                         # s: actuator 50 s travel + 2 s push (rover_base.ino)


def to_bgr(msg):
    """sensor_msgs/Image -> BGR numpy image (ZED: bgra8)."""
    ch = {'bgra8': 4, 'rgba8': 4, 'bgr8': 3, 'rgb8': 3, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        return None
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    conv = {'bgra8': cv2.COLOR_BGRA2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'rgb8': cv2.COLOR_RGB2BGR,
            'mono8': cv2.COLOR_GRAY2BGR}.get(msg.encoding)
    return cv2.cvtColor(a, conv) if conv is not None else a.copy()


class DriveCamera(Node):
    def __init__(self):
        super().__init__('drive_camera')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.speed = min(float(g('speed', 0.3)), MAX_SPEED)
        self.turn = min(float(g('turn_speed', 1.5)), MAX_TURN)
        self.width = int(g('width', 960))                 # picture width in the window (pixels)
        self.accel, self.turn_accel = float(g('accel', 1.0)), float(g('turn_accel', 4.0))
        self.pub = self.create_publisher(TwistStamped, g('cmd_topic',
                                                         '/diff_drive_controller/cmd_vel'), 10)
        self.create_subscription(Image, g('image_topic', zed_names.rgb_image()),
                                 self.on_image, qos_profile_sensor_data)
        self.img, self.img_time = None, 0.0
        self.held = set()
        self.v = self.w = 0.0                              # command now (ramped)
        self.stop_until = 0.0                              # keep sending 0 after a stop
        # linear actuator: rover_base passes /actuator/command to the Arduino ('A E' / 'A R' / ...)
        self.act_pub = self.create_publisher(String, '/actuator/command', 10)
        self.create_subscription(Float32, '/actuator/position', self.on_act_pos, 10)
        self.create_subscription(String, '/actuator/state', self.on_act_state, 10)
        self.act_pos, self.act_state, self.act_time = None, 'stopped', 0.0
        self.act_started = 0.0                             # when the actuator started moving
        self.act_sent, self.act_sent_time = None, 0.0      # last command sent (no auto-repeat)

    def on_image(self, msg):
        self.img, self.img_time = msg, time.monotonic()

    def on_act_pos(self, msg):
        self.act_pos, self.act_time = float(msg.data), time.monotonic()

    def on_act_state(self, msg):
        if msg.data != 'stopped' and msg.data != self.act_state:
            self.act_started = time.monotonic()
        self.act_state, self.act_time = msg.data, time.monotonic()

    def actuator(self, cmd):
        """'extend' / 'retract' / 'stop' -> rover_base -> Arduino. A held key repeats: send once."""
        now = time.monotonic()
        if cmd == self.act_sent and now - self.act_sent_time < 1.0:
            self.act_sent_time = now
            return
        self.act_sent, self.act_sent_time = cmd, now
        self.act_pub.publish(String(data=cmd))
        self.get_logger().info(f'actuator: {cmd}')

    def act_moving(self):
        return self.act_state in ('extending', 'retracting') and \
            time.monotonic() - self.act_time < 2.0

    def act_text(self):
        """Actuator line for the picture + its colour."""
        if time.monotonic() - self.act_time > 2.0:
            return 'ACTUATOR: no data from the Arduino (rover_base running?)', (0, 0, 255)
        pct = f'{100 * self.act_pos:.0f} %' if self.act_pos is not None else '? %'
        if self.act_moving():
            t = time.monotonic() - self.act_started
            return (f'ACTUATOR {self.act_state.upper()}  {pct}   {t:.0f} s of ~{FULL_MOVE:.0f} s'
                    '   (X = stop)', (0, 165, 255))
        where = {'0 %': '  (fully in)', '100 %': '  (fully out)'}.get(pct, '')
        return f'actuator stopped  {pct}{where}', (255, 255, 255)

    def target(self):
        h = self.held
        v = self.speed * (('fwd' in h) - ('back' in h))
        w = self.turn * (('left' in h) - ('right' in h))
        if v != 0.0 and w != 0.0:
            w *= 0.6                                       # curve, not a spin
        return v, w

    def step(self, dt):
        """Called every 50 ms: ramp towards the keys' command and publish it."""
        tv, tw = self.target()
        self.v += max(-self.accel * dt, min(self.accel * dt, tv - self.v))
        self.w += max(-self.turn_accel * dt, min(self.turn_accel * dt, tw - self.w))
        if not self.held and abs(self.v) < 0.02:
            self.v = 0.0
        if not self.held and abs(self.w) < 0.05:
            self.w = 0.0
        moving = self.held or self.v or self.w
        if moving:
            self.stop_until = time.monotonic() + 0.5
        if moving or time.monotonic() < self.stop_until:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x, m.twist.angular.z = float(self.v), float(self.w)
            self.pub.publish(m)

    def stop(self):
        """Wheels only (key released, clicked outside the window ...)."""
        self.held.clear()
        self.v = self.w = 0.0
        self.stop_until = time.monotonic() + 0.5

    def stop_all(self):
        """Space / red STOP button: wheels AND actuator."""
        self.stop()
        self.act_sent = None                               # always send this one
        self.actuator('stop')

    def state(self):
        if not (self.v or self.w):
            return 'STOPPED'
        parts = []
        if self.v:
            parts.append('FORWARD' if self.v > 0 else 'BACKWARD')
        if self.w:
            parts.append('LEFT' if self.w > 0 else 'RIGHT')
        return ' + '.join(parts) + f'  {abs(self.v):.2f} m/s'

    def frame(self):
        """Camera picture (or a grey 'no picture' frame) with the speed + keys written on it."""
        h = int(self.width * 9 / 16)
        img = to_bgr(self.img) if self.img is not None else None
        if img is not None:
            img = cv2.resize(img, (self.width, int(self.width * img.shape[0] / img.shape[1])))
            h = img.shape[0]
        else:
            img = np.full((h, self.width, 3), 60, np.uint8)
        if time.monotonic() - self.img_time > 2.0:
            cv2.putText(img, 'NO CAMERA PICTURE (is the ZED plugged into USB 3?)',
                        (20, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        band = img.copy()
        cv2.rectangle(band, (0, 0), (self.width, 72), (0, 0, 0), -1)
        cv2.rectangle(band, (0, h - 54), (self.width, h), (0, 0, 0), -1)
        img = cv2.addWeighted(band, 0.55, img, 0.45, 0)
        colour = (0, 255, 0) if (self.v or self.w) else (255, 255, 255)
        cv2.putText(img, self.state(), (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
        cv2.putText(img, f'speed {self.speed:.2f} m/s   turn {self.turn:.1f} rad/s',
                    (self.width - 400, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        text, colour = self.act_text()
        cv2.putText(img, text, (12, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        cv2.putText(img, 'DRIVE: HOLD arrows / W A S D    + / - = speed    '
                    'camera looks FORWARD only', (12, h - 32), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1)
        cv2.putText(img, 'ACTUATOR: E = extend   R = retract   X = stop      '
                    'Space = STOP ALL', (12, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1)
        return img


class Window:
    def __init__(self, node):
        self.n = node
        self.root = tk.Tk()
        self.root.title('Rover - camera + keyboard driving + actuator (backup)')
        self.label = tk.Label(self.root, bg='black')
        self.label.pack()
        bar = tk.Frame(self.root)
        bar.pack(fill='x')
        self.s_speed = tk.Scale(bar, from_=0.05, to=MAX_SPEED, resolution=0.01, orient='horizontal',
                                length=360, label='driving speed (m/s)', takefocus=0,
                                command=lambda v: setattr(self.n, 'speed', float(v)))
        self.s_speed.set(self.n.speed)
        self.s_speed.pack(side='left', padx=10)
        self.s_turn = tk.Scale(bar, from_=0.2, to=MAX_TURN, resolution=0.1, orient='horizontal',
                               length=360, label='turning speed (rad/s)', takefocus=0,
                               command=lambda v: setattr(self.n, 'turn', float(v)))
        self.s_turn.set(self.n.turn)
        self.s_turn.pack(side='left', padx=10)
        for s in (self.s_speed, self.s_turn):           # keys must drive, not move the slider
            s.bind('<ButtonRelease-1>', lambda e: self.root.focus_force())
        tk.Button(bar, text='STOP ALL', bg='red', fg='white', width=8, takefocus=0,
                  command=self.n.stop_all).pack(side='right', padx=10)
        act = tk.Frame(self.root)                        # actuator buttons
        act.pack(fill='x', pady=(0, 6))
        tk.Label(act, text='Linear actuator (moves by itself ~52 s):').pack(side='left', padx=10)
        for text, cmd in (('EXTEND  (E)', 'extend'), ('RETRACT  (R)', 'retract'),
                          ('STOP actuator  (X)', 'stop')):
            tk.Button(act, text=text, width=16, takefocus=0,
                      command=lambda c=cmd: self.act(c)).pack(side='left', padx=6)
        self.pending = {}                                # key -> scheduled release (auto-repeat)
        self.root.bind('<KeyPress>', self.on_press)
        self.root.bind('<KeyRelease>', self.on_release)
        self.root.bind('<FocusOut>', lambda e: self.n.stop() if e.widget is self.root else None)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.photo = None
        self.alive = True
        self.last = time.monotonic()
        self.root.after(50, self.tick)
        self.root.focus_force()

    def act(self, cmd):
        self.n.act_sent = None                           # a button click always sends
        self.n.actuator(cmd)
        self.root.focus_force()                          # keys keep working after a click

    def on_press(self, e):
        k = e.keysym
        if k in ('space',):
            self.n.stop_all()
        elif k in ACT_KEYS:
            self.n.actuator(ACT_KEYS[k])
        elif k in ('plus', 'equal', 'KP_Add'):
            self.s_speed.set(min(MAX_SPEED, self.n.speed + 0.05))
        elif k in ('minus', 'KP_Subtract'):
            self.s_speed.set(max(0.05, self.n.speed - 0.05))
        elif k in KEYS:
            job = self.pending.pop(KEYS[k], None)
            if job:
                self.root.after_cancel(job)              # auto-repeat: the key is still held
            self.n.held.add(KEYS[k])

    def on_release(self, e):
        a = KEYS.get(e.keysym)
        if a:                                            # X sends release+press while a key is
            self.pending[a] = self.root.after(          # held (auto-repeat): wait a moment
                60, lambda a=a: (self.n.held.discard(a), self.pending.pop(a, None)))

    def tick(self):
        if not self.alive:
            return
        if not rclpy.ok():
            return self.close()
        now = time.monotonic()
        rclpy.spin_once(self.n, timeout_sec=0.0)
        self.n.step(now - self.last)
        self.last = now
        ok, ppm = cv2.imencode('.ppm', self.n.frame())
        if ok:
            self.photo = tk.PhotoImage(data=ppm.tobytes())
            self.label.configure(image=self.photo)
        self.root.after(50, self.tick)

    def close(self):
        if not self.alive:
            return
        self.n.stop()
        if self.n.act_moving():                          # don't leave it moving on its own
            self.n.act_sent = None
            self.n.actuator('stop')
        for _ in range(5):
            self.n.step(0.05)
            time.sleep(0.02)
        self.alive = False
        self.root.destroy()


def main():
    # Ctrl+C / closing the launch: stop the rover, then close the window (Tk would ignore it)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = DriveCamera()
    w = Window(n)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: w.root.after(0, w.close))
    w.root.mainloop()
    n.stop()
    n.step(0.05)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
