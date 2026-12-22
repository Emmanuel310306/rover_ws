"""
set_speed: change the rover's speed WHILE it is running (real_nav or sim_nav), no restart needed.

    ros2 run rover_navigation set_speed 0.4          # driving speed 0.4 m/s
    ros2 run rover_navigation set_speed 0.4 1.5      # + spin-turn speed 1.5 rad/s
    ros2 run rover_navigation set_speed              # show the current speeds

Limits: driving 0.05 - 0.74 m/s (0.74 = motors flat out), turning 0.2 - 2.8 rad/s.
The change lasts until the launch is stopped. To make it the start value next time:
    ros2 launch rover_navigation real_nav.launch.py speed:=0.4 turn_speed:=1.5
"""
import sys

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node

MAX_SPEED, MAX_TURN = 0.74, 2.8


def dbl(name, v):
    return Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                     double_value=float(v)))


def arr(name, v):
    return Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                                     double_array_value=[float(x) for x in v]))


class SetSpeed(Node):
    def __init__(self):
        super().__init__('set_speed')

    def call(self, node, srv_type, suffix, req):
        cli = self.create_client(srv_type, f'/{node}/{suffix}')
        if not cli.wait_for_service(timeout_sec=5.0):
            sys.exit(f'{node} is not running - start real_nav.launch.py (or sim_nav) first')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if fut.result() is None:
            sys.exit(f'no answer from {node}')
        return fut.result()

    def get(self, node, names):
        r = self.call(node, GetParameters, 'get_parameters', GetParameters.Request(names=names))
        return r.values

    def set(self, node, params):
        r = self.call(node, SetParameters, 'set_parameters', SetParameters.Request(parameters=params))
        for p, res in zip(params, r.results):
            if not res.successful:
                self.get_logger().warn(f'{node} {p.name}: {res.reason}')


def main():
    args = [a for a in rclpy.utilities.remove_ros_args(sys.argv)[1:]]
    rclpy.init()
    n = SetSpeed()
    cs, vs = 'controller_server', 'velocity_smoother'
    v_now, w_now = n.get(cs, ['FollowPath.desired_linear_vel',
                              'FollowPath.rotate_to_heading_angular_vel'])
    vmax = n.get(vs, ['max_velocity', 'min_velocity'])
    mx, mn = list(vmax[0].double_array_value), list(vmax[1].double_array_value)
    v, w = v_now.double_value, w_now.double_value
    if args:
        v = min(max(float(args[0]), 0.05), MAX_SPEED)
        if len(args) > 1:
            w = min(max(float(args[1]), 0.2), MAX_TURN)
        mx[0], mx[2], mn[2] = v, w, -w
        # smoother first (it limits), then the controller
        n.set(vs, [arr('max_velocity', mx), arr('min_velocity', mn)])
        n.set(cs, [dbl('FollowPath.desired_linear_vel', v),
                   dbl('FollowPath.rotate_to_heading_angular_vel', w)])
        print(f'SET: driving {v:.2f} m/s, spin turns {w:.2f} rad/s')
    else:
        print(f'NOW: driving {v:.2f} m/s, spin turns {w:.2f} rad/s '
              f'(limit in smoother: {mx[0]:.2f} m/s, {mx[2]:.2f} rad/s)')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
