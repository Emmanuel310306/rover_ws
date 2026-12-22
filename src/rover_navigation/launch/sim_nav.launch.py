"""
EVERYTHING for camera navigation in SIMULATION, one command:

    ros2 launch rover_navigation sim_nav.launch.py

  Gazebo arena + rover (starting zone)  ->  stereo depth camera
  -> RTAB-Map VSLAM (map + rover position)  ->  Nav2 (path + obstacle avoidance)  ->  wheels
  RViz: click "2D Goal Pose" on the map, or in another terminal:
        ros2 run rover_navigation go_to_zone excavation
        ros2 run rover_navigation go_to_zone construction

STORED MAP: map once (drive around), Ctrl+C, save it, then navigate on it:
        ros2 run rover_navigation save_map sim_map --db ~/.ros/rover_vslam.db
        ros2 launch rover_navigation sim_nav.launch.py stored_map:=sim_map
"""
import os
import time

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rover_navigation import stored_map


def stored_or_normal(context):
    """VSLAM + Nav2: normal (new / continued map) or on a STORED map (stored_map:=name)."""
    nav = get_package_share_directory('rover_navigation')
    lc = lambda n: LaunchConfiguration(n).perform(context)
    inc = lambda f, args: GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', f)),
        launch_arguments=args.items())])
    vslam = {'use_sim_time': 'true', 'new_map': lc('new_map'),
             'wall_matching': lc('wall_matching'),
             'grid_3d': 'true'}            # coloured 3-D camera map on /cloud_map (kept, not fading)
    navargs = {'use_sim_time': 'true', 'map': lc('map')}
    extra = []
    with open(os.path.join(nav, 'config', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    if lc('stored_map'):
        db, yml = stored_map.resolve(lc('stored_map'))
        print(f'[sim_nav] NAVIGATING ON STORED MAP {db} (localization only)')
        vslam.update({'localization': 'true', 'new_map': 'false', 'database': db})
        params = stored_map.add_stored_layer(params)
        extra = stored_map.map_server_nodes(yml, True) + [stored_map.combiner_node('/stored_map', True)]
    else:
        # every simulation run is stored LIVE in ~/rover_maps/sim_runs/sim_<date>_<time>/
        if lc('new_map') == 'true':
            name = time.strftime('sim_%Y%m%d_%H%M%S')
            run = os.path.expanduser(os.path.join('~/rover_maps/sim_runs', name))
            os.makedirs(run, exist_ok=True)
            vslam['database'] = os.path.join(run, name + '.db')
            extra = [Node(package='rover_navigation', executable='live_map_saver', output='screen',
                          parameters=[{'out_dir': run, 'name': name, 'period': 30.0,
                                       'use_sim_time': True}])]
            print(f'[sim_nav] camera map of this run (stored live): {run}/')
        if lc('live_map') == 'true':
            params = stored_map.add_live_layer(params)
            extra.append(stored_map.combiner_node('/vslam_map', True))
    pf = os.path.expanduser('~/.ros/nav2_params_sim.yaml')
    with open(pf, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    navargs['params_file'] = pf
    return [TimerAction(period=8.0, actions=[inc('vslam.launch.py', vslam)]),
            TimerAction(period=12.0, actions=[inc('navigation.launch.py', navargs)] + extra)]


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
        DeclareLaunchArgument('live_map', default_value='false',
                              description='Nav2 also plans on the camera map being built'),
        DeclareLaunchArgument('stored_map', default_value='',
                              description='navigate on a saved map (name from save_map)'),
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
        # 2. VSLAM (after the rover and camera are up) + 3. Nav2
        OpaqueFunction(function=stored_or_normal),
        # 4. RViz
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
