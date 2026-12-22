"""
REAL ROVER: camera navigation with the ZED 2 + Arduino Mega. One command:

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation real_nav.launch.py
    ros2 launch rover_navigation real_nav.launch.py port:=/dev/ttyACM1 cam_x:=0.20 cam_z:=0.55

Then (2nd terminal):  ros2 run rover_navigation go_to_zone excavation      (one goal)
                 or:  ros2 run rover_navigation mission                    (cycles until Ctrl+C)

OPTIONS
  speed:=0.4             driving speed m/s (default 0.25, max 0.74 = motors flat out)
  turn_speed:=1.5        spin-turn speed rad/s (default 2.8 = motors flat out)
                         change WHILE driving:  ros2 run rover_navigation set_speed 0.4 [1.5]
  odom_source:=wheel_imu rover position from wheel encoders + ZED gyroscope only
                         (default 'fused' = encoders + gyroscope + camera images)
  invert_drive:=true     forward/back AND left/right swapped? reverses the motors in software
  new_map:=false         continue the LAST run's camera map (or database:=<file.db>)
  live_map:=true         Nav2 also plans on the camera map being built (remembers obstacles;
                         default false = fading voxels only - drift cannot create fake walls)
  stored_map:=last       navigate on the newest STORED RUN (every run is stored live)
  stored_map:=my_map     NAVIGATE ON A SAVED MAP (from: ros2 run rover_navigation save_map my_map):
                         RTAB-Map only localizes in it (map not changed), Nav2 plans on it + the
                         arena walls. Start the rover where the mapping run started.
CAMERA MAP: every run is stored automatically in ~/rover_maps/runs/run_<date>_<time>.db
  export it (2-D + coloured 3-D):  ros2 run rover_navigation save_map <name>

BEFORE starting: rover in the STARTING ZONE centre, FACING the EXCAVATION ZONE; Arduino Serial
Monitor CLOSED (only one program can use the USB port).

  Arduino (rover_base.ino) <-USB-> rover_base : drives the wheels, wheel speed -> /wheel/odom
  ZED 2 (zed_wrapper)                          : colour + depth + visual-inertial odometry
                                                 (/zed/zed_node/odom) + gyroscope (imu/data)
  EKF (robot_localization, config/ekf_real.yaml): FUSES wheels + camera + gyro
                                                 -> TF odom -> base_footprint
  static TF base_footprint -> zed_camera_link  : where the camera is mounted (cam_x/y/z/pitch)
  static TF odom -> zed_odom                   : camera mount offset (camera odometry frame)
  RTAB-Map (vslam.launch.py)                   : 3-D map, place recognition -> TF map -> odom
  obstacles_detection + STVL (Nav2 costmaps)   : rocks from the depth camera (floor removed)
  Nav2 (navigation.launch.py)                  : walls map (transparent walls!) + path + steering
  world -> map = start pose                    : zones in arena metres (go_to_zone / mission)

STOP: Ctrl+C here stops everything; the Arduino stops the motors 0.5 s after the last command.
"""
import glob
import os
import shutil
import time

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_navigation import stored_map

Z = '/zed/zed_node/'
MAX_SPEED = 0.74      # m/s  : wheels 94 rpm x 0.075 m radius
MAX_TURN = 2.8        # rad/s: spin on the spot with the wheels at full speed


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    nav = get_package_share_directory('rover_navigation')
    hw = get_package_share_directory('rover_hardware')
    desc = get_package_share_directory('rover_description')
    gz = get_package_share_directory('rover_gazebo')
    zed = get_package_share_directory('zed_wrapper')
    inc = lambda path, args: GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items())])

    # ---- camera mount on the rover (from base_footprint = ground, centre between the wheels) ----
    cx, cy, cz, cp = (float(lc(n)) for n in ('cam_x', 'cam_y', 'cam_z', 'cam_pitch'))
    level = abs(cp) < 1e-6
    # ZED settings for the rover, written for this launch (mount pose depends on the arguments)
    override = os.path.expanduser('~/.ros/zed_rover_override.yaml')
    os.makedirs(os.path.dirname(override), exist_ok=True)
    with open(override, 'w') as f:
        f.write(f'''# written by real_nav.launch.py - do not edit (change the launch arguments instead)
/**:
  ros__parameters:
    general:
      grab_frame_rate: 15            # half load: camera position (TF) must not lag
    pos_tracking:
      # the ZED's own odometry frame is 'zed_odom' (starts at the camera); a fixed link
      # odom -> zed_odom = camera mount puts the rover centre exactly at the start point
      odometry_frame: 'zed_odom'
      two_d_mode: {'true' if level else 'false'}   # ground rover: stay on the floor plane
      fixed_z_value: 0.0
      reset_odom_with_loop_closure: false   # smooth odometry; RTAB-Map does the corrections
''')
    # ---- camera map: EVERY RUN IS STORED, LIVE ----
    # database:=auto (default): new_map:=true  -> new folder ~/rover_maps/runs/run_<date>_<time>/
    #                               run_<..>.db (RTAB-Map) + .pgm/.yaml + _cloud.ply (live_map_saver,
    #                               rewritten every 30 s while driving)
    #                           new_map:=false -> continue the newest run's map
    new_map = lc('new_map') == 'true'
    runs = os.path.expanduser('~/rover_maps/runs')
    os.makedirs(runs, exist_ok=True)
    latest = os.path.join(runs, 'latest.db')
    stored = lc('stored_map')
    stored_yaml = None
    if stored:                                          # navigate on a saved map
        database, stored_yaml = stored_map.resolve(stored)
        new_map = False
        print(f'[real_nav] NAVIGATING ON STORED MAP {database} (localization only, not changed)'
              f'\n[real_nav] Nav2 map = {stored_yaml} + arena walls')
    elif lc('database') == 'auto':
        if new_map:
            name = time.strftime('run_%Y%m%d_%H%M%S')
            os.makedirs(os.path.join(runs, name), exist_ok=True)
            database = os.path.join(runs, name, name + '.db')
        else:
            old = sorted(glob.glob(os.path.join(runs, 'run_*.db'))
                         + glob.glob(os.path.join(runs, 'run_*', 'run_*.db')), key=os.path.getmtime)
            if not old:
                raise RuntimeError('new_map:=false but no stored run in ' + runs)
            database = old[-1]
    else:
        database = os.path.expanduser(lc('database'))
        if new_map and os.path.isfile(database):       # never delete a map: keep a copy
            keep = os.path.expanduser('~/rover_maps/last_run')
            os.makedirs(keep, exist_ok=True)
            shutil.move(database, os.path.join(keep, os.path.basename(database)))
            print(f'[real_nav] previous map kept in {keep}/')
    if not stored:
        if os.path.lexists(latest):
            os.remove(latest)
        os.symlink(database, latest)
        print(f'[real_nav] camera map of this run (stored live): {os.path.dirname(database)}/'
              + ('  (new)' if new_map else '  (continued)'))
    live = lc('live_map') == 'true' and not stored

    # ---- rover position source (EKF): wheels + gyro [+ camera images] ----
    with open(os.path.join(nav, 'config', 'ekf_real.yaml')) as f:
        ekf = yaml.safe_load(f)
    src = lc('odom_source')
    if src not in ('fused', 'wheel_imu'):
        raise RuntimeError("odom_source must be 'fused' or 'wheel_imu'")
    if src == 'wheel_imu':
        ekf_p = ekf['ekf_filter_node']['ros__parameters']
        for k in [k for k in ekf_p if k.startswith('odom1')]:
            del ekf_p[k]
    ekf_file = os.path.expanduser('~/.ros/ekf_real.yaml')
    with open(ekf_file, 'w') as f:
        yaml.safe_dump(ekf, f, sort_keys=False)
    print(f'[real_nav] rover position from: '
          + ('wheel encoders + ZED gyroscope + ZED camera images' if src == 'fused'
             else 'wheel encoders + ZED gyroscope'))

    # Nav2 settings = nav2_params.yaml + real-rover overrides (config/nav2_real.yaml: fast spin turns)
    def merge(a, b):
        for k, v in b.items():
            a[k] = merge(a.get(k, {}), v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
        return a
    with open(os.path.join(nav, 'config', 'nav2_params.yaml')) as f:
        nav_params = yaml.safe_load(f)
    with open(os.path.join(nav, 'config', 'nav2_real.yaml')) as f:
        merge(nav_params, yaml.safe_load(f))
    # speed:= / turn_speed:= launch options
    fp = nav_params['controller_server']['ros__parameters']['FollowPath']
    vs = nav_params['velocity_smoother']['ros__parameters']
    if lc('speed'):
        v = min(max(float(lc('speed')), 0.05), MAX_SPEED)
        fp['desired_linear_vel'] = v
        fp['regulated_linear_scaling_min_speed'] = min(fp['regulated_linear_scaling_min_speed'], v)
        fp['min_approach_linear_velocity'] = min(fp['min_approach_linear_velocity'], v)
        vs['max_velocity'][0] = v
    if lc('turn_speed'):
        w = min(max(float(lc('turn_speed')), 0.2), MAX_TURN)
        fp['rotate_to_heading_angular_vel'] = w
        vs['max_velocity'][2], vs['min_velocity'][2] = w, -w
    print(f"[real_nav] speed {fp['desired_linear_vel']:.2f} m/s, "
          f"spin turns {fp['rotate_to_heading_angular_vel']:.2f} rad/s")
    if stored:
        nav_params = stored_map.add_stored_layer(nav_params)
    elif live:
        nav_params = stored_map.add_live_layer(nav_params)
        print('[real_nav] Nav2 also plans on the live camera map (remembers what it saw)')
    nav_params_file = os.path.expanduser('~/.ros/nav2_params_real.yaml')
    with open(nav_params_file, 'w') as f:
        f.write('# written by real_nav.launch.py - edit config/nav2_params.yaml / nav2_real.yaml\n')
        yaml.safe_dump(nav_params, f, sort_keys=False)

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'rover.urdf.xacro')]), value_type=str)
    sx, sy, syaw = lc('start_x'), lc('start_y'), lc('start_yaw')

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # Arduino bridge: drives the wheels; wheel odometry only as a topic (the EKF fuses it)
        Node(package='rover_hardware', executable='rover_base', output='screen',
             parameters=[os.path.join(hw, 'config', 'rover_base.yaml'),
                         {'port': lc('port'), 'publish_tf': False, 'odom_frame': 'wheel_odom'}]
                        + ([{'invert_drive': lc('invert_drive') == 'true'}] if lc('invert_drive') else []),
             remappings=[('diff_drive_controller/odom', '/wheel/odom')]),
        # ZED 2: images, depth, visual-inertial odometry + IMU (no TF: the EKF publishes odom)
        inc(os.path.join(zed, 'launch', 'zed_camera.launch.py'),
            {'camera_model': 'zed2', 'publish_tf': 'false', 'publish_map_tf': 'false',
             'publish_imu_tf': 'true', 'publish_urdf': 'true',
             'ros_params_override_path': override}),
        # FUSION: wheels + camera + gyro -> TF odom -> base_footprint (+ odom topic for Nav2)
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='log', parameters=[ekf_file],
             remappings=[('odometry/filtered', '/diff_drive_controller/odom')]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='odom_to_zed_odom',
             arguments=['--x', str(cx), '--y', str(cy), '--z', str(cz),
                        '--frame-id', 'odom', '--child-frame-id', 'zed_odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
             arguments=['--x', str(cx), '--y', str(cy), '--z', str(cz), '--pitch', str(cp),
                        '--frame-id', 'base_footprint', '--child-frame-id', 'zed_camera_link']),
        # arena (world) -> map: the map starts at the rover's start pose
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
             arguments=['--x', sx, '--y', sy, '--z', '0', '--yaw', syaw,
                        '--frame-id', 'world', '--child-frame-id', 'map']),
        Node(package='rover_gazebo', executable='arena_marker.py'),
        # VSLAM on top of the ZED odometry, + depth points, floor removal (obstacles)
        TimerAction(period=12.0, actions=[inc(os.path.join(nav, 'launch', 'vslam.launch.py'), {
            'use_sim_time': 'false', 'visual_odometry': 'false',
            'base_frame': 'base_footprint', 'odom_frame': 'odom', 'force_3dof': 'true',
            'new_map': 'true' if new_map else 'false', 'database': database,
            'localization': 'true' if stored else 'false',
            'grid_3d': 'true',     # keep a COLOURED 3-D map (/cloud_map) - stays, does not fade
            'rgb_topic': Z + 'rgb/color/rect/image',
            'depth_topic': Z + 'depth/depth_registered',
            'camera_info_topic': Z + 'rgb/color/rect/camera_info'})]),
        # Nav2 with the walls map
        TimerAction(period=16.0, actions=[inc(os.path.join(nav, 'launch', 'navigation.launch.py'),
                                              {'use_sim_time': 'false', 'map': lc('map'),
                                               'params_file': nav_params_file})]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav_real.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ] + (stored_map.map_server_nodes(stored_yaml, False) if stored else []) + (
        [stored_map.combiner_node('/stored_map' if stored else '/vslam_map', False)]
        if (stored or live) else []) + ([
        # store the 2-D + coloured 3-D map WHILE driving (every 30 s + on Ctrl+C)
        Node(package='rover_navigation', executable='live_map_saver', output='screen',
             parameters=[{'out_dir': os.path.dirname(database),
                          'name': os.path.basename(database)[:-3], 'period': 30.0}]),
    ] if not stored else [])


def generate_launch_description():
    nav = get_package_share_directory('rover_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0', description='Arduino USB port'),
        # ZED mount: zed_camera_link (centre of the camera's bottom screw hole) relative to the
        # ground point under the centre of the 4 wheels. MEASURE on the real rover.  <-- TUNE
        DeclareLaunchArgument('cam_x', default_value='0.175', description='m forward'),
        DeclareLaunchArgument('cam_y', default_value='0.0', description='m to the left'),
        DeclareLaunchArgument('cam_z', default_value='0.56', description='m above the ground'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0',
                              description='rad, + = tilted DOWN (keep 0 if possible)'),
        # start pose in the arena (centre of the Starting zone, facing the Excavation zone)
        DeclareLaunchArgument('start_x', default_value='1.0'),
        DeclareLaunchArgument('start_y', default_value='4.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'arena_walls.yaml')),
        DeclareLaunchArgument('new_map', default_value='true',
                              description='true = start an empty camera map, false = continue '
                                          'the map in "database"'),
        DeclareLaunchArgument('live_map', default_value='false',
                              description='true = Nav2 also plans on the camera map being built '
                                          '(obstacles seen during the run are remembered; any '
                                          'position drift becomes permanent wrong walls)'),
        DeclareLaunchArgument('stored_map', default_value='',
                              description='navigate on a saved map: name from save_map '
                                          '(~/rover_maps/<name>/) or a .db path'),
        DeclareLaunchArgument('database', default_value='auto',
                              description='camera map file. auto = ~/rover_maps/runs/run_<date>.db '
                                          '(a saved one: ~/rover_maps/<name>/<name>.db)'),
        DeclareLaunchArgument('speed', default_value='',
                              description='driving speed m/s (empty = 0.25 from the config, max 0.74)'),
        DeclareLaunchArgument('turn_speed', default_value='',
                              description='spin-turn speed rad/s (empty = 2.8 from the config = max)'),
        DeclareLaunchArgument('odom_source', default_value='fused',
                              description='fused = encoders + ZED gyro + ZED camera; '
                                          'wheel_imu = encoders + ZED gyro only'),
        DeclareLaunchArgument('invert_drive', default_value='',
                              description='true = forward/back and left/right swapped (empty = '
                                          'rover_base.yaml)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
