"""
actuator: move the LINEAR ACTUATOR by itself - to check it, nothing else moves.

    ros2 run rover_navigation actuator extend     # fully OUT  (always the whole 50 s + 2 s)
    ros2 run rover_navigation actuator retract    # fully IN   (always the whole 50 s + 2 s)
    ros2 run rover_navigation actuator stop
    ros2 run rover_navigation actuator 50%        # to 50 % of the stroke (estimated by time)
    ros2 run rover_navigation actuator            # where is it?
    (1 = extend, 0 = retract also work, like actuator_test.ino)

It shows the position every 2 s until the actuator stops. Ctrl+C = the actuator stops.

Works two ways, it picks by itself:
  * real_nav / manual_drive running (rover_base has the Arduino's USB port): the command goes
    through ROS (/actuator/command), the position comes from /actuator/position.
  * nothing running: it talks to the Arduino directly over USB (rover_base.ino must be on it;
    port from rover_base.yaml, other port: --port /dev/ttyACM1). Close the Arduino IDE's Serial
    Monitor first. Opening the port restarts the Arduino, so the position starts at 0 % - a full
    extend / retract still runs the whole 50 s, so it always reaches the end.
"""
import argparse
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Float32, String

FULL_MOVE = 52.0           # s: 50 s travel + 2 s push at the end (rover_base.ino)
WORDS = {'extend': 'extend', 'out': 'extend', 'e': 'extend', '1': 'extend', 'dig': 'extend',
         'retract': 'retract', 'in': 'retract', 'back': 'retract', 'r': 'retract', '0': 'retract',
         'dump': 'retract', 'home': 'home', 'stop': 'stop', 's': 'stop', 'status': None}
SERIAL = {'extend': 'A E', 'retract': 'A R', 'home': 'A H', 'stop': 'A S'}
STATE = {1: 'EXTENDING', -1: 'RETRACTING', 0: 'stopped'}


def parse_command(text):
    """'extend' / 'retract' / ... / '50%' -> (word for /actuator/command, target % or None)."""
    if text is None:
        return None, None
    t = text.strip().lower()
    if t in WORDS:
        return WORDS[t], None
    if t.endswith('%'):
        try:
            pct = min(max(float(t[:-1]), 0.0), 100.0)
        except ValueError:
            pct = None
        if pct is not None:
            return f'{pct:.0f}', pct
    raise SystemExit(f"actuator: unknown command '{text}'. Use: extend | retract | stop | home | "
                     "50%  (or no command = show the position)")


def default_port():
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        f = os.path.join(get_package_share_directory('rover_hardware'), 'config', 'rover_base.yaml')
        with open(f) as fh:
            return yaml.safe_load(fh)['rover_base']['ros__parameters']['port']
    except Exception:
        return '/dev/ttyACM0'


class RosLink(Node):
    """rover_base is running: command on /actuator/command, state from /actuator/*."""

    def __init__(self):
        super().__init__('actuator_cli')
        self.pub = self.create_publisher(String, '/actuator/command', 10)
        self.pos, self.dir, self.fresh = None, None, False
        self.create_subscription(Float32, '/actuator/position', self.on_pos, 10)
        self.create_subscription(String, '/actuator/state', self.on_state, 10)
        self.name = 'ROS (rover_base is running)'

    def on_pos(self, msg):
        self.pos = msg.data * 100.0

    def on_state(self, msg):
        self.dir = {'extending': 1, 'retracting': -1}.get(msg.data, 0)
        self.fresh = True

    def rover_base_there(self, wait):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pub.get_subscription_count() > 0:
                return True
        return False

    def send(self, word):
        self.pub.publish(String(data=word))

    def poll(self):
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.fresh and self.pos is not None:
            self.fresh = False
            return self.pos, self.dir
        return None

    def close(self):
        pass


class SerialLink:
    """Nothing running: talk to rover_base.ino over USB ourselves."""

    def __init__(self, port):
        import serial
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
        except (serial.SerialException, OSError) as e:
            raise SystemExit(f'actuator: cannot open {port} ({e}).\n  Arduino plugged in? '
                             '(ls /dev/ttyACM*)  Arduino IDE Serial Monitor still open? -> close '
                             'it.  Other port: --port /dev/ttyACM1') from None
        self.name = f'USB {port} (direct, nothing else running)'
        self.buf = b''

    def wait_ready(self):
        """The Mega restarts when the port opens: wait for its first lines."""
        end = time.monotonic() + 6.0
        while time.monotonic() < end:
            for line in self.lines():
                if line.startswith('# rover_base') or line.startswith('A ') or \
                        line.startswith('E '):
                    time.sleep(0.2)
                    self.ser.reset_input_buffer()
                    return True
        return False

    def lines(self):
        self.buf += self.ser.read(256)
        *done, self.buf = self.buf.split(b'\n')
        return [d.decode(errors='ignore').strip() for d in done]

    def send(self, word):
        self.ser.write((SERIAL.get(word, f'A {word}') + '\n').encode())

    def poll(self):
        last = None
        for line in self.lines():
            p = line.split()
            if len(p) == 3 and p[0] == 'A':
                try:
                    last = (float(p[1]), int(p[2]))
                except ValueError:
                    pass
        return last

    def close(self):
        self.ser.close()


def follow(link, word, target):
    """Print the position until the actuator has moved and stopped again."""
    t0 = time.monotonic()
    moved, last_print, last_dir, pos = False, 0.0, None, None
    limit = 5.0 if word == 'stop' else FULL_MOVE + 15.0
    while time.monotonic() - t0 < limit:
        st = link.poll()
        if st is None:
            continue
        pos, d = st
        t = time.monotonic() - t0
        moved = moved or d != 0
        if d != last_dir or t - last_print >= 2.0:
            print(f'  [{t:4.0f} s]  {STATE.get(d, d):10s}  {pos:3.0f} %', flush=True)
            last_print, last_dir = t, d
        if word == 'stop' and d == 0:
            print(f'actuator STOPPED at about {pos:.0f} %')
            return True
        if moved and d == 0:
            print(f'DONE in {t:.0f} s - actuator at about {pos:.0f} %')
            return True
        if not moved and t > 3.0:
            if target is not None and abs(pos - target) <= 1.0:
                print(f'already at {pos:.0f} %')
                return True
            print('the Arduino did not start the actuator (rover_base.ino on it?)')
            return False
    if pos is None:
        print('no actuator report from the Arduino (rover_base.ino on it?)')
    else:
        print(f'still moving after {limit:.0f} s - stopping it')
        link.send('stop')
    return False


def main():
    ap = argparse.ArgumentParser(
        prog='ros2 run rover_navigation actuator',
        description='Move the linear actuator by itself: extend | retract | stop | home | 50%')
    ap.add_argument('command', nargs='?', help='extend | retract | stop | home | 50%% '
                    '(nothing = show the position)')
    ap.add_argument('--port', default=None, help='Arduino port when nothing else is running '
                    '(default: rover_base.yaml)')
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    word, target = parse_command(args.command)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C -> we stop it first
    ros = RosLink()
    link = ros
    try:
        if not ros.rover_base_there(5.0):
            link = SerialLink(args.port or default_port())
            print(f'actuator: rover_base is not running -> {link.name}; waiting for the '
                  'Arduino to start ...', flush=True)
            if not link.wait_ready():
                raise SystemExit('actuator: no answer from the Arduino - is rover_base.ino '
                                 'uploaded? (actuator_test.ino only works in the Serial Monitor)')
        else:
            print(f'actuator: via {link.name}', flush=True)
        if word is None:
            end, st = time.monotonic() + 2.0, None
            while time.monotonic() < end and st is None:
                st = link.poll()
            if st is None:
                print('no actuator report (yet)')
            else:
                print(f'actuator {STATE.get(st[1], st[1])}, at about {st[0]:.0f} %' + (
                    '  (direct USB: the Arduino just restarted, so this always starts at 0 %)'
                    if link is not ros else ''))
            return
        what = {'extend': 'EXTEND fully (50 s)', 'retract': 'RETRACT fully (50 s)',
                'home': 'HOME = retract fully (50 s)', 'stop': 'STOP'}.get(word, f'go to {word} %')
        print(f'actuator: {what}   (Ctrl+C = stop)', flush=True)
        link.send(word)
        follow(link, word, target)
    except KeyboardInterrupt:
        link.send('stop')
        time.sleep(0.3)
        print('\nCtrl+C: actuator stopped')
    finally:
        link.close()
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
