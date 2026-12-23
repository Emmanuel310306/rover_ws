"""
speed_window: a small window with two sliders to change the rover's speed WHILE it runs
(real_nav opens it by itself; the mission keeps running - the next metres use the new speed).

    ros2 run rover_navigation speed_window            # any time real_nav / sim_nav is running
    ros2 launch rover_navigation real_nav.launch.py speed_window:=false     # don't open it

    driving speed  0.05 - 0.74 m/s   (0.74 = motors flat out)
    turning speed  0.2  - 2.8 rad/s  (spin turns on the spot)
Let go of a slider -> applied at once (same as: ros2 run rover_navigation set_speed 0.4 1.5).
The start value for next time: real_nav.launch.py speed:=0.4 turn_speed:=1.5
"""
import signal

import rclpy
import tkinter as tk
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from rover_navigation.set_speed import MAX_SPEED, MAX_TURN, arr, dbl

CS, VS = 'controller_server', 'velocity_smoother'


class SpeedNode(Node):
    def __init__(self):
        super().__init__('speed_window')
        self.cli = {(n, k): self.create_client(t, f'/{n}/{k}')
                    for n in (CS, VS) for k, t in (('get_parameters', GetParameters),
                                                   ('set_parameters', SetParameters))}
        self.futs = []

    def ready(self):
        return all(c.service_is_ready() for c in self.cli.values())

    def read(self, done):
        """Ask Nav2 for the speeds in use; done(v, w, vmax_arr, vmin_arr) when they arrive."""
        f1 = self.cli[(CS, 'get_parameters')].call_async(GetParameters.Request(
            names=['FollowPath.desired_linear_vel', 'FollowPath.rotate_to_heading_angular_vel']))
        f2 = self.cli[(VS, 'get_parameters')].call_async(GetParameters.Request(
            names=['max_velocity', 'min_velocity']))
        self.futs.append(((f1, f2), lambda r1, r2: done(
            r1.values[0].double_value, r1.values[1].double_value,
            list(r2.values[0].double_array_value), list(r2.values[1].double_array_value))))

    def write(self, v, w, mx, mn, done):
        mx, mn = list(mx), list(mn)
        mx[0], mx[2], mn[2] = v, w, -w
        f1 = self.cli[(VS, 'set_parameters')].call_async(SetParameters.Request(
            parameters=[arr('max_velocity', mx), arr('min_velocity', mn)]))   # smoother first
        f2 = self.cli[(CS, 'set_parameters')].call_async(SetParameters.Request(
            parameters=[dbl('FollowPath.desired_linear_vel', v),
                        dbl('FollowPath.rotate_to_heading_angular_vel', w)]))
        self.futs.append(((f1, f2), lambda r1, r2: done(
            all(r.successful for r in r1.results + r2.results), mx, mn)))

    def poll(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        for item in list(self.futs):
            futs, cb = item
            if all(f.done() for f in futs):
                self.futs.remove(item)
                if all(f.result() is not None for f in futs):
                    cb(*(f.result() for f in futs))


class Window:
    def __init__(self, node):
        self.n = node
        self.mx = self.mn = None
        self.root = tk.Tk()
        self.root.title('Rover speed')
        self.status = tk.Label(self.root, text='waiting for Nav2 ...', width=46, anchor='w')
        self.status.pack(padx=10, pady=(8, 0))
        self.s_v = tk.Scale(self.root, from_=0.05, to=MAX_SPEED, resolution=0.01, length=380,
                            orient='horizontal', label='driving speed (m/s)', state='disabled')
        self.s_v.pack(padx=10)
        self.s_w = tk.Scale(self.root, from_=0.2, to=MAX_TURN, resolution=0.1, length=380,
                            orient='horizontal', label='turning speed on the spot (rad/s)',
                            state='disabled')
        self.s_w.pack(padx=10, pady=(0, 8))
        for s in (self.s_v, self.s_w):
            s.bind('<ButtonRelease-1>', lambda e: self.apply())
            s.bind('<KeyRelease>', lambda e: self.apply())
        self.loaded = False
        self.asked = False
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(100, self.tick)

    def tick(self):
        if not rclpy.ok():
            return self.close()
        self.n.poll()
        if not self.loaded and not self.asked and self.n.ready():
            self.asked = True
            self.n.read(self.loaded_values)
        self.root.after(100, self.tick)

    def loaded_values(self, v, w, mx, mn):
        self.mx, self.mn, self.loaded = mx, mn, True
        for s, val in ((self.s_v, v), (self.s_w, w)):
            s.configure(state='normal')
            s.set(val)
        self.status.configure(text=f'now: {v:.2f} m/s, spin {w:.1f} rad/s - move a slider')

    def apply(self):
        if not self.loaded:
            return
        v, w = float(self.s_v.get()), float(self.s_w.get())
        self.status.configure(text='setting ...')

        def done(ok, mx, mn):
            if ok:
                self.mx, self.mn = mx, mn
            self.status.configure(text=(f'SET: {v:.2f} m/s, spin {w:.1f} rad/s' if ok else
                                        'Nav2 refused the new speed'))
        self.n.write(v, w, self.mx, self.mn, done)

    def close(self):
        self.root.destroy()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = SpeedNode()
    w = Window(n)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: w.root.after(0, w.close))
    w.root.mainloop()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
