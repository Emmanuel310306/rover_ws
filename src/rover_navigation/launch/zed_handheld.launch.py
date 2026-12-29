"""
HANDHELD VSLAM TEST with the real ZED 2 (no rover needed).

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation zed_handheld.launch.py

Hold the ZED in your hand and walk slowly around the room. RViz shows:
  * the camera image
  * the 3-D map being built (points in the real colours of your room)
  * the camera's path (yellow line, where it thinks it has been)
Come back to where you started: RTAB-Map recognises the place ("loop closure") and snaps the map
together.

  ZED camera node (GPU)  ->  colour image + depth + visual-INERTIAL odometry (camera + IMU)
  RTAB-Map               ->  map, place recognition, drift removal  (TF map -> odom)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_navigation import zed_names

Z = '/zed/zed_node/'


def generate_launch_description():
    nav = get_package_share_directory('rover_navigation')
    zed = get_package_share_directory('zed_wrapper')
    inc = lambda path, args: GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items())])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('new_map', default_value='true'),
        DeclareLaunchArgument('database', default_value='~/.ros/zed_handheld.db'),

        # 1. ZED 2 driver: images, depth, and its own visual-inertial odometry (TF odom -> zed_camera_link)
        #    publish_map_tf false: RTAB-Map publishes map -> odom
        inc(os.path.join(zed, 'launch', 'zed_camera.launch.py'),
            {'camera_model': 'zed2', 'publish_map_tf': 'false', 'publish_tf': 'true'}),

        # 2. RTAB-Map on top of the ZED odometry (6-DoF: the camera is carried by hand)
        TimerAction(period=6.0, actions=[inc(os.path.join(nav, 'launch', 'vslam.launch.py'), {
            'use_sim_time': 'false',
            'visual_odometry': 'false',          # use the ZED's own tracking
            'base_frame': 'zed_camera_link',
            'odom_frame': 'odom',
            'force_3dof': 'false',
            'grid_3d': 'true',                   # coloured 3-D map
            'max_obstacle_height': '0',          # keep everything (ceiling, shelves, ...)
            'new_map': LaunchConfiguration('new_map'),
            'database': LaunchConfiguration('database'),
            'rgb_topic': zed_names.rgb_image(Z),
            'depth_topic': Z + 'depth/depth_registered',
            'camera_info_topic': zed_names.rgb_info(Z),
        })]),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', zed_names.rviz_config(os.path.join(nav, 'rviz', 'zed_handheld.rviz'))],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
