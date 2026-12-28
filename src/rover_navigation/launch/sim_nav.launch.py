"""
EVERYTHING for camera navigation in SIMULATION, one command:

    ros2 launch rover_navigation sim_nav.launch.py

  Gazebo arena + rover (starting zone)  ->  stereo depth camera
  -> RTAB-Map VSLAM (map + rover position)  ->  Nav2 (path + obstacle avoidance)  ->  wheels
  RViz: click "2D Goal Pose" on the map, or in another terminal:
        ros2 run rover_navigation go_to_zone excavation
        ros2 run rover_navigation go_to_zone construction

START ANYWHERE (as in the competition: position and direction chosen by the judges):
        ros2 launch rover_navigation sim_nav.launch.py tag_align:=true x:=0.8 y:=3.7 yaw:=2.5

AUTOMATIC DIG + DUMP LOOP (dig point -> P4 -> berm -> P4 -> next dig point ..., see mission.py;
the simulated bucket curls up / turns down like the real one, one stroke = dig_time, default 50 s):
        ros2 launch rover_navigation sim_nav.launch.py mission:=dig dig_time:=5
  + true_position:=true = DEMO: position straight from Gazebo (the simulated camera odometry gets
    lost after a few trips in the plain arena) - to watch the dig loop for many trips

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
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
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
    # true_position:=true = DEMO: the rover's position is Gazebo's TRUE pose (true_odom), the camera
    # odometry is off and RTAB-Map only draws the map -> it never gets lost (watch many trips)
    demo = lc('true_position') == 'true'
    demo_nodes = []
    if demo:
        vslam.update({'visual_odometry': 'false', 'exact_odometry': 'true'})
        demo_nodes = [
            Node(package='rover_navigation', executable='true_odom', name='true_odom',
                 output='screen', parameters=[{'use_sim_time': True}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_demo',
                 arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                 parameters=[{'use_sim_time': True}])]
        print('[sim_nav] DEMO (true_position:=true): rover position = Gazebo\'s TRUE position, no '
              'camera odometry - for watching the mission; the real rover has no such thing')
    with open(os.path.join(nav, 'config', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    if lc('stored_map'):
        db, yml = stored_map.resolve(lc('stored_map'))
        print(f'[sim_nav] NAVIGATING ON STORED MAP {db} (localization only)')
        vslam.update({'localization': 'true', 'new_map': 'false', 'database': db})
        known_only = lc('known_only') == 'true'
        params = stored_map.add_stored_layer(params, known_only)
        extra = [stored_map.combiner_node('/stored_map', True, known_only=known_only,
                                          stored_yaml=yml)]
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
        if lc('live_map') in ('true', 'auto', ''):
            known_only = lc('known_only') == 'true'
            params = stored_map.add_live_layer(params, known_only)
            extra.append(stored_map.combiner_node('/vslam_map', True, known_only=known_only))
            print('[sim_nav] paths: STRAIGHT lines, ' + (
                'ONLY on floor the camera has seen (path ends at the edge of the seen floor and '
                'grows as the camera sees more)' if known_only else 'also over unseen floor'))
    pf = os.path.expanduser('~/.ros/nav2_params_sim.yaml')
    with open(pf, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    navargs['params_file'] = pf
    dig_loop = lc('mission') == 'dig' or (lc('mission') == 'true' and lc('waypoints') == 'dig')
    dig_time = float(lc('dig_time') or 52.0)
    mission = [TimerAction(period=20.0, actions=[Node(
        package='rover_navigation', executable='mission', name='mission', output='screen',
        emulate_tty=True, parameters=[{'use_sim_time': True,
                                       'waypoints': 'dig' if dig_loop else lc('waypoints') or 'click',
                                       # simulated actuator + bucket (actuator:=false = drive only)
                                       'actuator': dig_loop and lc('actuator') != 'false',
                                       'home_at_start': False,
                                       'dig_time': dig_time, 'dump_time': dig_time,
                                       'first_dig': int(lc('first_dig') or 1),
                                       # the simulated wheels do not slip: turn as fast as
                                       # the real rover really does (its 1.5 command ~ 0.7 rad/s)
                                       # - faster spins lose the camera odometry here
                                       'turn_speed': 0.7, 'max_turn_cmd': 1.0,
                                       'imu_topic': '/stereo/imu',
                                       'wheel_odom_topic': '/diff_drive_controller/odom',
                                       'run_time': float(lc('run_time') or 0.0),
                                       'zone_wait': float(lc('zone_wait') or 0.0)}])])] \
        if lc('mission') == 'true' or dig_loop else []
    speed_win = [Node(package='rover_navigation', executable='speed_window', output='log',
                      parameters=[{'use_sim_time': True}])] if lc('speed_window') == 'true' else []
    if lc('tag_align') == 'true':
        # rover anywhere in the Starting zone, facing any way: camera odometry -> find the tags,
        # turn to the Excavation zone -> only then map + Nav2 (+ mission)
        align = Node(package='rover_navigation', executable='arena_align', name='arena_align',
                     output='screen', parameters=[{
                         'use_sim_time': True, 'map_origin': [1.0, 4.0, 0.0],
                         'tags_file': os.path.join(nav, 'config', 'start_tags.yaml'),
                         'max_turn_cmd': 2.0,
                         'image_topic': '/stereo/left/image_raw',
                         'camera_info_topic': '/stereo/left/camera_info',
                         'odom_topic': '/odom', 'odom_tf_frame': 'odom', 'imu_topic': '/stereo/imu',
                         'wheel_odom_topic': '/diff_drive_controller/odom',
                         'reset_odom_service': '' if demo else '/rgbd_odometry/reset_odom_to_pose'}])
        started = []

        def on_align(event):
            if started or b'ARENA ALIGNED' not in event.text:
                return None
            started.append(True)
            return [inc('vslam.launch.py', dict(vslam, stage='slam')),
                    TimerAction(period=4.0, actions=[inc('navigation.launch.py', navargs)] + extra)] \
                + ([TimerAction(period=12.0, actions=mission[0].actions)] if mission else [])
        view = [Node(package='rover_navigation', executable='align_view', output='log',
                     parameters=[{'use_sim_time': True, 'image_topic': '/stereo/left/image_raw',
                                  'tags_file': os.path.join(nav, 'config', 'start_tags.yaml')}])] \
            if lc('camera_window') == 'true' else []
        return demo_nodes + speed_win + view + [
            TimerAction(period=8.0, actions=[inc('vslam.launch.py', dict(vslam, stage='odom'))]),
            TimerAction(period=10.0, actions=[align]),
            RegisterEventHandler(OnProcessIO(target_action=align, on_stdout=on_align,
                                             on_stderr=on_align))]
    return demo_nodes + speed_win + [TimerAction(period=8.0, actions=[inc('vslam.launch.py', vslam)]),
            TimerAction(period=12.0, actions=[inc('navigation.launch.py', navargs)] + extra)] + mission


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
        DeclareLaunchArgument('mission', default_value='false',
                              description='true = start the mission (loops YOUR points from '
                                          'RViz, or the zones with waypoints:=zones); dig = '
                                          'automatic dig + dump loop'),
        DeclareLaunchArgument('actuator', default_value='',
                              description='mission:=dig: false = do not dig / dump (the bucket stays '
                                          'down, the rover only drives the loop)'),
        DeclareLaunchArgument('true_position', default_value='false',
                              description='DEMO: rover position = Gazebo\'s true pose (camera odometry '
                                          'off, never lost) - to watch the mission for many trips'),
        DeclareLaunchArgument('dig_time', default_value='50',
                              description='s for one bucket stroke of the simulated actuator '
                                          '(dig = curl up, dump = turn down; real rover: 50)'),
        DeclareLaunchArgument('first_dig', default_value='1',
                              description='mission:=dig: dig point to start with'),
        DeclareLaunchArgument('waypoints', default_value='click',
                              description='mission: click = YOUR points from RViz (Waypoint mode '
                                          '-> Nav2 Goal clicks -> Start Waypoint Following); '
                                          'zones = built-in excavation <-> construction loop'),
        DeclareLaunchArgument('run_time', default_value='0', description='mission: s, 0 = no limit'),
        DeclareLaunchArgument('zone_wait', default_value='0',
                              description='mission: s it stops at each point (0 = drives on)'),
        DeclareLaunchArgument('speed_window', default_value='true',
                              description='open the speed window (2 sliders, live)'),
        DeclareLaunchArgument('live_map', default_value='auto',
                              description='Nav2 plans on the camera map being built (auto = '
                                          'true; false = walls map + voxels only, old way)'),
        DeclareLaunchArgument('stored_map', default_value='',
                              description='navigate on a saved map (name from save_map)'),
        DeclareLaunchArgument('known_only', default_value='true',
                              description='paths only on floor the camera has seen (live: the '
                                          'path ends at the edge of the seen floor and grows)'),
        DeclareLaunchArgument('wall_matching', default_value='false',
                              description='true = position from matching the depth camera to '
                                          'the fixed arena walls map'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'arena_walls.yaml'),
                              description='arena map: arena_walls.yaml (default, rocks found by '
                                          'the camera) or arena_layout.yaml (walls + rocks)'),
        DeclareLaunchArgument('world', default_value='arena.sdf',
                              description='Gazebo world in rover_gazebo/worlds, e.g. '
                                          'arena_test_rocks.sdf (extra rocks not in any map)'),

        DeclareLaunchArgument('tag_align', default_value='false',
                              description='true = rover starts anywhere in the Starting zone, '
                                          'facing any way (x, y, yaw below): finds itself with '
                                          'the wall tags and turns to the Excavation zone'),
        DeclareLaunchArgument('camera_window', default_value='true',
                              description='tag_align: window with the camera picture + the tags it sees'),
        DeclareLaunchArgument('x', default_value='1.0', description='rover start x (arena m)'),
        DeclareLaunchArgument('y', default_value='4.0', description='rover start y (arena m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='rover start heading (rad)'),

        # 1. Gazebo + rover + controllers (map frame from VSLAM)
        inc(gz, 'sim.launch.py', {'slam': 'true', 'rviz': 'false',
                                  'world': LaunchConfiguration('world'),
                                  # the simulated actuator: one bucket stroke takes dig_time
                                  'actuator_time': LaunchConfiguration('dig_time'),
                                  'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                                  'yaw': LaunchConfiguration('yaw'),
                                  # tag_align: the map frame is fixed in the arena
                                  **{'map_' + k: PythonExpression(
                                      [f"'{v}' if '", LaunchConfiguration('tag_align'),
                                       "' == 'true' else '", LaunchConfiguration(k), "'"])
                                     for k, v in (('x', '1.0'), ('y', '4.0'), ('yaw', '0.0'))},
                                  'tags_file': PythonExpression(
                                      ["'" + os.path.join(nav, 'config', 'start_tags.yaml')
                                       + "' if '", LaunchConfiguration('tag_align'),
                                       "' == 'true' else ''"]),
                                  'headless': LaunchConfiguration('headless')}),
        # 2. VSLAM (after the rover and camera are up) + 3. Nav2
        OpaqueFunction(function=stored_or_normal),
        # 4. RViz
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
