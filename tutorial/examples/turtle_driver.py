"""turtle_driver.py - ONE node that is a PUBLISHER and a SUBSCRIBER and has a PARAMETER.
It reads the turtle's position (subscriber), drives it (publisher) and turns back before a wall.
Exactly the pattern of our rover's nodes: read sensors -> decide -> send a speed command.

    terminal 1:  ros2 run turtlesim turtlesim_node
    terminal 2:  python3 ~/rover_ws/tutorial/examples/turtle_driver.py
                 python3 ~/rover_ws/tutorial/examples/turtle_driver.py --ros-args -p speed:=3.0
    while it runs, terminal 3:   ros2 param set /turtle_driver speed 0.5
"""
import rclpy
from geometry_msgs.msg import Twist           # speed command: linear (m/s) + angular (rad/s)
from rclpy.node import Node
from turtlesim.msg import Pose                # turtle position: x, y, theta


class TurtleDriver(Node):
    def __init__(self):
        super().__init__('turtle_driver')
        self.declare_parameter('speed', 1.5)                           # PARAMETER, changeable live
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)          # PUBLISHER
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)       # SUBSCRIBER
        self.pose = None
        self.create_timer(0.1, self.control)                           # decide 10 times a second

    def on_pose(self, msg):
        self.pose = msg                                                # just remember the newest

    def control(self):
        if self.pose is None:
            return                                                     # no sensor data yet
        speed = self.get_parameter('speed').value
        cmd = Twist()
        near_wall = not (1.5 < self.pose.x < 9.5 and 1.5 < self.pose.y < 9.5)
        cmd.linear.x = speed * (0.3 if near_wall else 1.0)
        cmd.angular.z = 2.0 if near_wall else 0.0                      # turn left near a wall
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = TurtleDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # no "stop" message needed: turtlesim stops the turtle by itself 1 s after the last command
    # (our Arduino does the same with the wheels after 0.5 s - a safety rule)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
