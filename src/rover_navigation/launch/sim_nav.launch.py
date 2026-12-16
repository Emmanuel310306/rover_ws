"""
EVERYTHING for camera navigation in SIMULATION, one command:

    ros2 launch rover_navigation sim_nav.launch.py

  Gazebo arena + rover (starting zone)  ->  stereo depth camera
  -> RTAB-Map VSLAM (map + rover position)  ->  Nav2 (path + obstacle avoidance)  ->  wheels
  RViz: click "2D Goal Pose" on the map, or in another terminal:
        ros2 run rover_navigation go_to_zone excavation
        ros2 run rover_navigation go_to_zone construction
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('rover_navigation')
    gz = get_package_share_directory('rover_gazebo')
    # GroupAction keeps each included file's arguments inside it (otherwise e.g. rviz:=false
    # given to sim.launch.py would leak out and switch off this file's RViz)
    inc = lambda pkg_dir, f, args: GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', f)),
        launch_arguments=args.items())])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without window'),
        DeclareLaunchArgument('new_map', default_value='true'),
        DeclareLaunchArgument('wall_matching', default_value='false',
                              description='true = position from matching the depth camera to '
                                          'the fixed arena walls map'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'arena_walls.yaml'),
                              description='arena map: arena_walls.yaml (default, rocks found by '
                                          'the camera) or arena_layout.yaml (walls + rocks)'),
        DeclareLaunchArgument('world', default_value='arena.sdf',
                              description='Gazebo world in rover_gazebo/worlds, e.g. '
                                          'arena_test_rocks.sdf (extra rocks not in any map)'),

        # 1. Gazebo + rover + controllers (map frame from VSLAM)
        inc(gz, 'sim.launch.py', {'slam': 'true', 'rviz': 'false',
                                  'world': LaunchConfiguration('world'),
                                  'headless': LaunchConfiguration('headless')}),
        # 2. VSLAM, after the rover and camera are up
        TimerAction(period=8.0, actions=[
            inc(nav, 'vslam.launch.py', {'use_sim_time': 'true',
                                         'new_map': LaunchConfiguration('new_map'),
                                         'wall_matching': LaunchConfiguration('wall_matching')})]),
        # 3. Nav2
        TimerAction(period=12.0, actions=[
            inc(nav, 'navigation.launch.py', {'use_sim_time': 'true',
                                              'map': LaunchConfiguration('map')})]),
        # 4. RViz
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
