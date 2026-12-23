"""
go_to_zone: send the rover to a zone of the arena (Nav2 goal), and wait until it arrives.

    ros2 run rover_navigation go_to_zone excavation
    ros2 run rover_navigation go_to_zone construction
    ros2 run rover_navigation go_to_zone start
    ros2 run rover_navigation go_to_zone 5.0 2.5          (any point, arena metres)

Arena coordinates (same as Gazebo): origin = inner corner at the Construction-Zone side,
x along the 9 m side towards the Excavation Zone, y along the 5 m side.
The goal is converted to the VSLAM 'map' frame with TF (world -> map).
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# zone centre (x, y) in arena metres        <-- change here if the arena layout changes
ZONES = {
    'start': (1.0, 4.0),
    'excavation': (7.5, 2.5),
    'construction': (1.0, 0.75),
}


ATTEMPTS = 3      # tries per goal before giving up


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class GoToZone(Node):
    def __init__(self):
        super().__init__('go_to_zone')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def lookup(self, target, source, timeout=10.0):
        end = self.get_clock().now() + Duration(seconds=timeout)
        while rclpy.ok() and self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tf.can_transform(target, source, Time()):
                return self.tf.lookup_transform(target, source, Time())
        raise RuntimeError(f'no TF {target} <- {source} (is the VSLAM launch running?)')

    def run(self, name, gx, gy):
        # arena (world) -> map
        t = self.lookup('map', 'world')
        q = t.transform.rotation
        wyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        mx = t.transform.translation.x + math.cos(wyaw) * gx - math.sin(wyaw) * gy
        my = t.transform.translation.y + math.sin(wyaw) * gx + math.cos(wyaw) * gy
        print(f'Going to {name}: arena ({gx:.2f}, {gy:.2f}) ...', flush=True)
        # known floor only: while the goal is on floor the camera has not seen yet, Nav2's path
        # ends at the edge of the seen floor (facing the goal) -> continue from there
        best, stuck = float('inf'), 0
        while True:
            status = self.send(mx, my)
            if status != 4:
                print(f'>>> FAILED to reach {name} (status {status})', flush=True)
                return False
            r = self.lookup('map', 'base_footprint')
            dist = math.hypot(mx - r.transform.translation.x, my - r.transform.translation.y)
            if dist <= 0.45:
                print(f'>>> ARRIVED at {name}', flush=True)
                return True
            best, stuck = (dist, 0) if dist < best - 0.2 else (best, stuck + 1)
            if stuck >= 3:
                print(f'>>> stopped {dist:.1f} m from {name}: no seen floor closer to it '
                      '(blocked? camera not seeing the floor?)', flush=True)
                return False
            print(f'   at the edge of the seen floor, {dist:.1f} m from {name}: looking further',
                  flush=True)
            time.sleep(1.0)

    def send(self, mx, my):
        # face the direction of travel
        r = self.lookup('map', 'base_footprint')
        rx, ry = r.transform.translation.x, r.transform.translation.y
        yaw = math.atan2(my - ry, mx - rx)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        # stamp 0 = "use the latest TF" (works in simulation and on the real rover)
        goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = yaw_to_quat(yaw)

        if not self.client.wait_for_server(timeout_sec=20.0):
            print('Nav2 is not running (no navigate_to_pose server).')
            return None
        send = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            print('Goal REJECTED by Nav2.')
            return None
        self.last_print = 0.0
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        return res.result().status          # 4 = STATUS_SUCCEEDED

    def feedback(self, fb):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_print > 2.0:
            self.last_print = now
            f = fb.feedback
            print(f'   distance left {f.distance_remaining:5.2f} m   '
                  f'time {f.navigation_time.sec:3d} s   recoveries {f.number_of_recoveries}',
                  flush=True)


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) == 1 and args[0].lower() in ZONES:
        name = args[0].lower()
        gx, gy = ZONES[name]
    elif len(args) == 2:
        name, gx, gy = 'point', float(args[0]), float(args[1])
    else:
        print(__doc__)
        print('zones:', ', '.join(ZONES))
        return
    rclpy.init()
    node = GoToZone()
    ok = False
    try:
        for attempt in range(1, ATTEMPTS + 1):     # a busy laptop / blocked view can fail a goal
            ok = node.run(name, gx, gy)
            if ok or attempt == ATTEMPTS:
                break
            print(f'--- retrying ({attempt + 1}/{ATTEMPTS}) ...', flush=True)
            time.sleep(2.0)
    except (RuntimeError, KeyboardInterrupt) as e:
        print(e)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
