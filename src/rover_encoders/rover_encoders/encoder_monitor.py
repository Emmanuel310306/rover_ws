"""
encoder_monitor: turns raw encoder counts into wheel speed / distance and shows them in RViz.

Works the same for simulation (fed by encoder_sim) and the real robot (fed by the
microcontroller bridge), because both publish /encoders/{left,right}/ticks.

Subscribes:  /encoders/left/ticks, /encoders/right/ticks   (std_msgs/Int64)
Publishes:   /encoders/left/rpm,  /encoders/right/rpm       (std_msgs/Float64, wheel rpm)
             /encoders/left/distance, /encoders/right/distance (std_msgs/Float64, metres)
             /encoders/markers  (visualization_msgs/MarkerArray: text above the wheels in RViz)
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int64
from visualization_msgs.msg import Marker, MarkerArray

# Front wheel positions in base_footprint (x forward, y left), from the CAD model
LEFT_WHEEL_XY = (0.221, 0.26)
RIGHT_WHEEL_XY = (0.221, -0.26)


class Side:
    def __init__(self):
        self.ticks = None
        self.prev_ticks = None
        self.prev_time = None
        self.rpm = 0.0


class EncoderMonitor(Node):
    def __init__(self):
        super().__init__('encoder_monitor')
        self.declare_parameter('counts_per_motor_rev', 48.0)
        self.declare_parameter('gear_ratio', 52.1)
        self.declare_parameter('wheel_radius', 0.075)
        self.declare_parameter('display_rate', 10.0)
        self.declare_parameter('marker_frame', 'base_footprint')

        self.cpr = (self.get_parameter('counts_per_motor_rev').value
                    * self.get_parameter('gear_ratio').value)
        self.radius = self.get_parameter('wheel_radius').value
        self.frame = self.get_parameter('marker_frame').value

        self.sides = {'left': Side(), 'right': Side()}
        self.pubs = {}
        for s in self.sides:
            self.create_subscription(Int64, f'encoders/{s}/ticks',
                                     lambda m, s=s: self.on_ticks(s, m), 10)
            self.pubs[s] = (self.create_publisher(Float64, f'encoders/{s}/rpm', 10),
                            self.create_publisher(Float64, f'encoders/{s}/distance', 10))
        self.marker_pub = self.create_publisher(MarkerArray, 'encoders/markers', 10)
        self.create_timer(1.0 / self.get_parameter('display_rate').value, self.update)

    def on_ticks(self, side, msg):
        self.sides[side].ticks = msg.data

    def update(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        for name, s in self.sides.items():
            if s.ticks is None:
                continue
            if s.prev_time is not None and now > s.prev_time:
                rev_per_s = (s.ticks - s.prev_ticks) / self.cpr / (now - s.prev_time)
                if abs(rev_per_s * 60.0) > 300.0:
                    # impossible speed (motors max ~94 rpm): Arduino restarted, counts reset to 0
                    rev_per_s = 0.0
                s.rpm = 0.6 * s.rpm + 0.4 * rev_per_s * 60.0   # light smoothing
                if abs(s.rpm) < 0.05:
                    s.rpm = 0.0
            s.prev_ticks, s.prev_time = s.ticks, now
            rpm_pub, dist_pub = self.pubs[name]
            rpm_pub.publish(Float64(data=s.rpm))
            dist_pub.publish(Float64(data=self.distance(s.ticks)))
        self.publish_markers()

    def distance(self, ticks):
        return ticks / self.cpr * 2.0 * math.pi * self.radius

    def text_marker(self, mid, xyz, text, size, rgb):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'encoders', mid
        m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        m.pose.orientation.w = 1.0
        m.scale.z = size
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        m.text = text
        return m

    def publish_markers(self):
        arr = MarkerArray()
        for i, (name, xy, rgb) in enumerate([('left', LEFT_WHEEL_XY, (0.1, 0.9, 0.1)),
                                              ('right', RIGHT_WHEEL_XY, (1.0, 0.3, 0.1))]):
            s = self.sides[name]
            if s.ticks is None:
                txt = f'{name.upper()} ENC\nno data'
            else:
                txt = (f'{name.upper()} ENC\n{s.ticks} ticks\n'
                       f'{s.rpm:+.1f} rpm\n{self.distance(s.ticks):+.2f} m')
            arr.markers.append(self.text_marker(i, (xy[0], xy[1], 0.95), txt, 0.07, rgb))
        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = EncoderMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
