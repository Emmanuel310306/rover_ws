#!/usr/bin/env python3
"""Publishes the arena STL + coloured zones as RViz markers in the 'world' frame."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

# Same transform as the <visual> in worlds/arena.sdf
MESH_POSE = (-1.424, 5.1, -0.328)          # xyz
MESH_QUAT = (0.7071068, 0.0, 0.0, 0.7071068)  # roll +90 deg (x, y, z, w)

ZONES = [  # name, centre x, centre y, size x, size y, rgba
    ('Starting zone', 1.0, 4.0, 2.0, 2.0, (0.3, 0.85, 0.3, 0.45)),
    ('Construction zone', 1.0, 0.75, 2.0, 1.5, (0.3, 0.4, 0.8, 0.45)),
    ('Excavation zone', 7.5, 2.5, 3.0, 5.0, (0.95, 0.45, 0.75, 0.45)),
]


class ArenaMarker(Node):
    def __init__(self):
        super().__init__('arena_marker')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, 'arena_markers', qos)
        self.create_timer(2.0, self.publish)
        self.publish()

    def publish(self):
        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = 'world'
        m.ns, m.id, m.type, m.action = 'arena', 0, Marker.MESH_RESOURCE, Marker.ADD
        m.mesh_resource = 'package://rover_gazebo/models/arena/meshes/world.STL'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = MESH_POSE
        (m.pose.orientation.x, m.pose.orientation.y,
         m.pose.orientation.z, m.pose.orientation.w) = MESH_QUAT
        m.scale.x = m.scale.y = m.scale.z = 0.001
        m.color.r, m.color.g, m.color.b, m.color.a = 0.85, 0.8, 0.65, 1.0
        arr.markers.append(m)
        for i, (name, x, y, sx, sy, c) in enumerate(ZONES):
            z = Marker()
            z.header.frame_id = 'world'
            z.ns, z.id, z.type, z.action = 'zones', i, Marker.CUBE, Marker.ADD
            z.pose.position.x, z.pose.position.y, z.pose.position.z = x, y, 0.003
            z.pose.orientation.w = 1.0
            z.scale.x, z.scale.y, z.scale.z = sx, sy, 0.004
            z.color.r, z.color.g, z.color.b, z.color.a = c
            arr.markers.append(z)
            t = Marker()
            t.header.frame_id = 'world'
            t.ns, t.id, t.type, t.action = 'zone_labels', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 0.4
            t.pose.orientation.w = 1.0
            t.scale.z = 0.25
            t.color.r = t.color.g = t.color.b = 0.1
            t.color.a = 1.0
            t.text = name
            arr.markers.append(t)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = ArenaMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
