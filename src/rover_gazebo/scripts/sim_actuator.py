#!/usr/bin/env python3
"""
sim_actuator.py (rover_gazebo) - SIMULATION ONLY: the linear actuator + digging bucket
(rover_description rover.bucket.xacro), answering EXACTLY like the real one (rover_base +
Arduino), so mission / actuator commands work unchanged:

    /actuator/command   std_msgs/String   extend | dig | retract | dump | home | stop | 0..100 (%)
    /actuator/state     std_msgs/String   extending | retracting | stopped          (10 Hz)
    /actuator/position  std_msgs/Float32  0.0 = fully retracted .. 1.0 = fully extended

and moves the bucket: Gazebo (/bucket/cmd_pos, rad) and RViz (/joint_states 'bucket_joint').
EXTEND = the bucket curls UP (scoops), RETRACT = it turns back DOWN flat (the sand drops) -
like the team's video of the real rover.

As the real firmware: a full move (extend / retract / home) always runs the whole stroke + a 2 s
end push, a percentage moves by time, reversing pauses 0.2 s. stroke_time = seconds for the whole
stroke (real rover: 50 s; sim_nav dig_time:= sets it shorter for watching).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64, String

FULL = {'extend': 1.0, 'dig': 1.0, 'retract': 0.0, 'dump': 0.0, 'home': 0.0}


class SimActuator(Node):
    def __init__(self):
        super().__init__('sim_actuator')
        p = self.declare_parameter
        self.stroke = max(1.0, float(p('stroke_time', 50.0).value))
        self.push = float(p('end_push', 2.0).value)
        self.open = float(p('open_angle', 1.6).value)           # rad, bucket fully curled up
        #                                                    (= bucket_open in rover.bucket.xacro)
        self.pos, self.target, self.way = 0.0, 0.0, 0             # way: +1 out, -1 in, 0 stopped
        self.run_left, self.pause = 0.0, 0.0                       # full move: time still to run
        self.last = None
        self.pub_pos = self.create_publisher(Float32, '/actuator/position', 10)
        self.pub_state = self.create_publisher(String, '/actuator/state', 10)
        self.pub_cmd = self.create_publisher(Float64, '/bucket/cmd_pos', 10)
        self.pub_joint = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(String, '/actuator/command', self.on_command, 10)
        self.create_timer(0.05, self.step)
        self.n = 0
        self.get_logger().info(f'simulated actuator + bucket ready (stroke {self.stroke:.0f} s)')

    def on_command(self, msg):
        c = msg.data.strip().lower().rstrip('%')
        if c == 'stop':
            self.target, self.run_left = self.pos, 0.0
            self.set_way(0)
            self.get_logger().info(f'actuator: stop ({self.pos * 100:.0f} %)')
            return
        if c in FULL:
            self.target, self.run_left = FULL[c], self.stroke + self.push
        else:
            try:
                self.target = min(max(float(c), 0.0), 100.0) / 100.0
            except ValueError:
                self.get_logger().warn(f"actuator: unknown command '{msg.data}' "
                                       '(extend / retract / home / stop / 0-100)')
                return
            self.run_left = 0.0
        way = 1 if self.target > self.pos else -1 if self.target < self.pos else \
            (1 if self.target >= 1.0 else -1)
        self.set_way(way)
        what = 'OUT (bucket curls up)' if way > 0 else 'IN (bucket turns down)'
        self.get_logger().info(f'actuator: {c} -> {what}')

    def set_way(self, way):
        if way and self.way and way != self.way:
            self.pause = 0.2                                       # reversing: short stop first
        self.way = way

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 0.5)
        self.last = now
        if self.pause > 0.0:
            self.pause -= dt
        elif self.way:
            self.pos = min(1.0, max(0.0, self.pos + self.way * dt / self.stroke))
            if self.run_left > 0.0:                                # full move: runs its time
                self.run_left -= dt
                if self.run_left <= 0.0:
                    self.set_way(0)
            elif (self.way > 0 and self.pos >= self.target) or \
                    (self.way < 0 and self.pos <= self.target):
                self.pos = self.target
                self.set_way(0)
        angle = self.pos * self.open
        self.pub_cmd.publish(Float64(data=angle))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name, js.position = ['bucket_joint'], [angle]
        self.pub_joint.publish(js)
        self.n += 1
        if self.n % 2 == 0:                                        # 10 Hz, like rover_base
            self.pub_pos.publish(Float32(data=float(self.pos)))
            state = 'extending' if self.way > 0 else 'retracting' if self.way < 0 else 'stopped'
            self.pub_state.publish(String(data=state))


def main():
    rclpy.init()
    n = SimActuator()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
