"""
REAL ROVER: camera navigation with the ZED 2 + Arduino Mega. One command:

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation real_nav.launch.py mission:=true

  -> EVERYTHING in one process: camera tilt/height measured from the floor (auto calibration),
     camera map built + stored WHILE driving, straight-line paths, rocks / bricks / pits avoided,
     and the mission loop until Ctrl+C. Rover in the Starting zone centre, FACING the Excavation
     zone, floor in front clear.
     YOUR POINTS: when the terminal says "MISSION READY", in RViz (Navigation 2 panel, left):
       1. "Waypoint / Nav Through Poses Mode"
       2. "Nav2 Goal" + click on the map = point 1; "Nav2 Goal" again = point 2, 3, ...
          (it stops within 15 cm of each point, facing any way - no final spin)
       3. "Start Waypoint Following"
     -> 1 -> 2 -> ... -> last -> 1 -> ... (no stop at the points). "Cancel" = stop, set new ones.
     waypoints:=zones = no clicking: start -> excavation -> construction -> excavation -> ...

Without mission:=true it only starts the rover; then RViz "Nav2 Goal", or (2nd terminal)
      ros2 run rover_navigation go_to_zone excavation      (one goal)
      ros2 run rover_navigation mission                    (the loop)

OPTIONS
  tag_align:=true        START ANYWHERE in the Starting zone, facing ANY way (judges place it):
                         the rover TURNS ON THE SPOT BY ITSELF right after the launch: looks for
                         the wall tags, turns to the Excavation zone (cases: see arena_align.py),
                         and only then starts mapping + Nav2 (+ mission). Tags: config/start_tags.yaml
  mission:=true          start the mission: it waits for YOUR points from RViz (above), then
                         loops them until Ctrl+C, driving straight on from point to point
                         (zone_wait:=10 = stop 10 s at each point, actuator:=true = dig/dump at
                         the points, run_time:=600 = stop after 10 min, back_out:=false = never
                         reverse)
  waypoints:=zones       mission without clicking: start -> excavation -> construction ->
                         excavation -> ... (built-in zone centres)
  mission:=dig           AUTOMATIC DIG + DUMP LOOP (actuator ON), until Ctrl+C:
                         dig point -> P4 -> berm -> P4 -> NEXT dig point (never the same one) ...
                         dig: faces the far wall + EXTEND; P4: turns to face the berm, straight
                         in, RETRACT (sand drops), reverses back to P4. With tag_align:=true =
                         the whole competition run in one command. Points / P4 / berm / bucket
                         reach: config/dig_mission.yaml. first_dig:=5 = start at dig point 5
  auto_calibrate:=false  do not measure the camera tilt at the start (use the saved values)
  speed window           opens by itself: 2 sliders = driving / turning speed, changed LIVE
                         (also during the mission; speed_window:=false = don't open it)
  speed:=0.4             driving speed m/s at the start (default 0.25, max 0.74 = flat out)
  turn_speed:=1.5        spin-turn speed rad/s (default 2.8 = motors flat out)
                         change WHILE driving:  ros2 run rover_navigation set_speed 0.4 [1.5]
  wheel_scale:=false     do not correct the encoder distance with the camera (default: the
                         encoder distance is compared with the ZED camera's while driving
                         straight and corrected live, saved in ~/rover_maps/wheel_scale.yaml)
                         RViz distance != real distance? TAPE-MEASURE it (2nd terminal):
                             ros2 run rover_navigation calibrate_distance
                         (drives 4 m, you type the real distance, it fixes + saves it; the
                         camera correction then only checks)
  odom_source:=wheel_imu rover position from wheel encoders + ZED gyroscope only
                         (default 'fused' = encoders + gyroscope + camera images)
  invert_drive:=true     forward/back AND left/right swapped? reverses the motors in software
  new_map:=false         continue the LAST run's camera map (or database:=<file.db>)
  live_map:=false        Nav2 plans WITHOUT the camera map being built (default: with it, so
                         obstacles seen earlier in the run are remembered)
  stored_map:=last       navigate on the newest STORED RUN (every run is stored live)
  stored_map:=my_map     NAVIGATE ON A SAVED MAP (from: ros2 run rover_navigation save_map my_map):
                         RTAB-Map only localizes in it (map not changed), Nav2 plans on it + the
                         arena walls. Start the rover where the mapping run started.
  known_only:=false      also plan over floor the camera has NOT seen. Default (true): the
                         blue path is ONLY on floor the camera has seen; a goal on unseen floor
                         -> the path ends at the edge of the seen floor nearest the goal, the
                         rover drives there facing the goal, and the path grows as it sees more
CAMERA MOUNT: tilt + height come from ~/rover_maps/camera_mount.yaml
                         (measure: ros2 run rover_navigation camera_calibrate), or cam_*:= args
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
import math
import os
import shutil
import time

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessIO
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from rover_navigation import zed_names
from launch_ros.parameter_descriptions import ParameterValue

from rover_navigation import stored_map
from rover_navigation.camera_mount import MOUNT_FILE, load_mount
from rover_navigation.wheel_scale import encoder_settings, saved_calibration

Z = '/zed/zed_node/'
MAX_SPEED = 0.74      # m/s  : wheels 94 rpm x 0.075 m radius
MAX_TURN = 2.8        # rad/s: spin on the spot with the wheels at full speed
ALIGN_RESULT = os.path.expanduser('~/.ros/arena_start.yaml')   # written by arena_align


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
    # calibration file (camera_calibrate), overridden by any cam_*:= launch argument
    mount, mount_src = load_mount()
    given = [n for n in mount if lc(n)]
    for n in given:
        mount[n] = float(lc(n))
    cx, cy, cz, cp, cr = (mount[n] for n in ('cam_x', 'cam_y', 'cam_z', 'cam_pitch', 'cam_roll'))
    print(f'[real_nav] camera mount: x {cx:.3f} y {cy:.3f} height {cz:.3f} m, tilt down '
          f'{math.degrees(cp):.1f} deg, sideways {math.degrees(cr):.1f} deg  (from {mount_src}'
          + (f'; launch args: {", ".join(given)}' if given else '') + ')')
    level = abs(cp) < 1e-6 and abs(cr) < 1e-6

    # ---- encoder distance scale: measured against the ZED camera (wheel_scale), saved ----
    base_yaml = os.path.join(hw, 'config', 'rover_base.yaml')
    enc_cpr, enc_r = encoder_settings(base_yaml)
    cal = saved_calibration(enc_cpr, enc_r)       # calibrate_distance (tape) / wheel_scale
    dist_scale, scale_src = cal['scale'], cal['note']
    print(f'[real_nav] encoders: {enc_cpr:.1f} counts per wheel turn, wheel radius {enc_r:.3f} m, '
          f'distance scale {dist_scale:.3f} ({scale_src})')
    # ZED settings for the rover, written for this launch (mount pose depends on the arguments)
    override = os.path.expanduser('~/.ros/zed_rover_override.yaml')
    os.makedirs(os.path.dirname(override), exist_ok=True)
    with open(override, 'w') as f:
        f.write(f'''# written by real_nav.launch.py - do not edit (change the launch arguments instead)
/**:
  ros__parameters:
    general:
      grab_frame_rate: 15            # half load: camera position (TF) must not lag
      pub_resolution: 'NATIVE'       # full-size pictures (ZED driver 5.0 default: half size)
    pos_tracking:
      # the ZED's own odometry frame is 'zed_odom' (starts at the camera); a fixed link
      # odom -> zed_odom = camera mount puts the rover centre exactly at the start point
      odometry_frame: 'zed_odom'
      two_d_mode: {'true' if level else 'false'}   # ground rover: stay on the floor plane
      fixed_z_value: 0.0
      reset_odom_with_loop_closure: false   # smooth odometry; RTAB-Map does the corrections
    sensors:
      publish_mag: false             # no compass (competition rule)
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
        stored_map.check_calibration(database)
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
    dig_loop = lc('mission') == 'dig' or (lc('mission') == 'true' and lc('waypoints') == 'dig')
    run_mission = lc('mission') == 'true' or dig_loop
    # actuator: on for the dig loop unless actuator:=false, else only with actuator:=true
    use_actuator = lc('actuator') == 'true' or (dig_loop and lc('actuator') != 'false')
    live_opt = lc('live_map')
    live = live_opt in ('true', 'auto', '') and not stored

    # ---- rover position source (EKF): wheels + gyro [+ camera images] ----
    with open(os.path.join(nav, 'config', 'ekf_real.yaml')) as f:
        ekf = yaml.safe_load(f)
    src = lc('odom_source')
    if src not in ('fused', 'wheel_imu'):
        raise RuntimeError("odom_source must be 'fused' or 'wheel_imu'")
    ekf_p = ekf['ekf_filter_node']['ros__parameters']
    if src == 'wheel_imu':
        for k in [k for k in ekf_p if k.startswith('odom1')]:
            del ekf_p[k]
    tag_align = lc('tag_align') == 'true'
    if tag_align and src == 'fused':
        # the rover turns a lot from the start: the ZED reports the pose of the CAMERA, which
        # swings around the rover centre -> let the EKF convert it (child frame + TF)
        ekf['ekf_filter_node']['ros__parameters']['odom1_pose_use_child_frame'] = True
    cam_turn_only = src == 'fused' and not cal['camera_distance']
    if cam_turn_only:
        # calibrate_distance (tape measure) found the CAMERA's distance wrong: use the camera
        # only for turning; the distance comes from the tape-calibrated wheel encoders
        ekf_p['odom1_config'][0] = ekf_p['odom1_config'][1] = False
    ekf_file = os.path.expanduser('~/.ros/ekf_real.yaml')
    with open(ekf_file, 'w') as f:
        yaml.safe_dump(ekf, f, sort_keys=False)
    print(f'[real_nav] rover position from: '
          + ('wheel encoders + ZED gyroscope + ZED camera images (camera for TURNING only: its '
             'distance was wrong in calibrate_distance)' if cam_turn_only
             else 'wheel encoders + ZED gyroscope + ZED camera images' if src == 'fused'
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
    known_only = lc('known_only') == 'true'
    if stored:
        nav_params = stored_map.add_stored_layer(nav_params, known_only)
        print('[real_nav] paths: STRAIGHT lines, ' + ('ONLY on floor the stored map has seen'
              if known_only else 'also over unmapped floor (known_only:=false)'))
    elif live:
        nav_params = stored_map.add_live_layer(nav_params, known_only)
        print('[real_nav] paths: STRAIGHT lines on the live camera map, ' + (
            'ONLY on floor the camera has seen (the path ends at the edge of the seen floor and '
            'grows as the camera sees more)' if known_only else 'also over unseen floor '
            '(known_only:=false)'))
    nav_params_file = os.path.expanduser('~/.ros/nav2_params_real.yaml')
    with open(nav_params_file, 'w') as f:
        f.write('# written by real_nav.launch.py - edit config/nav2_params.yaml / nav2_real.yaml\n')
        yaml.safe_dump(nav_params, f, sort_keys=False)

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'rover.urdf.xacro')]), value_type=str)
    sx, sy, syaw = lc('start_x'), lc('start_y'), lc('start_yaw')

    # ---- camera mount + auto calibration ----
    # explicit cam_z / cam_pitch / cam_roll on the launch line = "use exactly these" (no measuring)
    auto_cal = lc('auto_calibrate') == 'true' and not {'cam_z', 'cam_pitch', 'cam_roll'} & set(given)
    mount_node = Node(
        package='rover_navigation', executable='camera_mount', name='camera_mount', output='screen',
        parameters=[{**mount, 'auto_calibrate': auto_cal, 'save': True,
                     'wait_for_align': tag_align,
                     'calibrated_before': os.path.isfile(MOUNT_FILE),
                     'depth_topic': Z + 'depth/depth_registered',
                     'camera_info_topic': zed_names.rgb_info(Z)}])
    print('[real_nav] camera tilt + height: ' + ('MEASURED from the floor at the start (keep the '
          'floor in front of the camera clear)' if auto_cal else 'saved / given values'))

    # ---- after the mount is READY: VSLAM, Nav2, mission ----
    vslam_action = inc(os.path.join(nav, 'launch', 'vslam.launch.py'), {
        'use_sim_time': 'false', 'visual_odometry': 'false',
        'base_frame': 'base_footprint', 'odom_frame': 'odom', 'force_3dof': 'true',
        'new_map': 'true' if new_map else 'false', 'database': database,
        'localization': 'true' if stored else 'false',
        'grid_3d': 'true',     # keep a COLOURED 3-D map (/cloud_map) - stays, does not fade
        'rgb_topic': zed_names.rgb_image(Z),
        'depth_topic': Z + 'depth/depth_registered',
        'camera_info_topic': zed_names.rgb_info(Z)})
    nav_action = inc(os.path.join(nav, 'launch', 'navigation.launch.py'),
                     {'use_sim_time': 'false', 'map': lc('map'), 'params_file': nav_params_file})
    mission_actions = [TimerAction(period=12.0, actions=[Node(
        package='rover_navigation', executable='mission', name='mission', output='screen',
        emulate_tty=True,
        parameters=[{'actuator': use_actuator,
                     'waypoints': 'dig' if dig_loop else lc('waypoints') or 'click',
                     'first_dig': int(lc('first_dig') or 1),
                     'run_time': float(lc('run_time') or 0.0),
                     'zone_wait': float(lc('zone_wait') or 0.0),
                     'back_out': lc('back_out') == 'true'}])])] if run_mission else []
    if dig_loop:
        print('[real_nav] DIG LOOP starts by itself: dig point -> P4 -> berm -> P4 -> next dig '
              'point ... (actuator ' + ('ON' if use_actuator else 'OFF') + '; Ctrl+C here stops '
              'everything; points: config/dig_mission.yaml)')
    elif run_mission and lc('waypoints') == 'zones':
        print('[real_nav] MISSION starts by itself: start -> excavation -> construction -> '
              'excavation -> ... (Ctrl+C here stops everything)')
    elif run_mission:
        print('[real_nav] MISSION: when it says "MISSION READY", set YOUR points in RViz: '
              'Navigation 2 panel -> "Waypoint / Nav Through Poses Mode" -> "Nav2 Goal" clicks '
              '-> "Start Waypoint Following" (loops them; Ctrl+C here stops everything)')
    started = []

    def start_rest():
        if started:
            return []
        started.append(True)
        return [vslam_action, TimerAction(period=4.0, actions=[nav_action])] + mission_actions

    def on_mount_output(event):
        return start_rest() if b'CAMERA MOUNT READY' in event.text else None

    # ---- odometry: FUSION wheels + camera + gyro -> TF odom -> base_footprint (+ topic for Nav2) ----
    def odometry(zed_odom, start=None):
        """zed_odom = where the ZED's own odometry frame sits in odom (x, y, z, yaw).
        start = rover pose in the map at this moment (tag_align), else it starts at 0."""
        init = [{'initial_state': [start['x'], start['y'], 0.0, 0.0, 0.0, start['yaw']]
                 + [0.0] * 9}] if start else []
        return [
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 output='log', parameters=[ekf_file] + init,
                 remappings=[('odometry/filtered', '/diff_drive_controller/odom')]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='odom_to_zed_odom',
                 arguments=[a for k, v in zip(('x', 'y', 'z', 'yaw'), zed_odom)
                            for a in ('--' + k, str(v))]
                 + ['--frame-id', 'odom', '--child-frame-id', 'zed_odom'])]

    # ---- tag_align: find the rover in the arena, face the Excavation zone, then the rest ----
    tags_file = os.path.join(nav, 'config', 'start_tags.yaml')
    if tag_align:
        print('[real_nav] TAG ALIGN: the rover will TURN ON THE SPOT BY ITSELF now - keep clear')
        align = Node(package='rover_navigation', executable='arena_align', name='arena_align',
                     output='screen', parameters=[{
                         'map_origin': [float(sx), float(sy), float(syaw)], 'tags_file': tags_file,
                         'max_turn_cmd': MAX_TURN, 'result_file': ALIGN_RESULT,
                         'image_topic': zed_names.rgb_image(Z),
                         'camera_info_topic': zed_names.rgb_info(Z),
                         'odom_topic': Z + 'odom', 'imu_topic': Z + 'imu/data',
                         'wheel_odom_topic': '/wheel/odom'}])
        aligned = []

        def on_align(event):
            if aligned or b'ARENA ALIGNED' not in event.text:
                return None
            aligned.append(True)
            with open(ALIGN_RESULT) as f:
                r = yaml.safe_load(f)
            return odometry([r['odom_frame'][k] for k in ('x', 'y', 'z', 'yaw')], r['map']) + [
                TimerAction(period=60.0, actions=[OpaqueFunction(function=lambda ctx: start_rest())])]
        view = [Node(package='rover_navigation', executable='align_view', output='log',
                     parameters=[{'tags_file': tags_file,
                                  'image_topic': zed_names.rgb_image(Z)}])] \
            if lc('camera_window') == 'true' else []
        first = view + [align, RegisterEventHandler(OnProcessIO(
            target_action=align, on_stdout=on_align, on_stderr=on_align))]
    else:
        first = odometry([cx, cy, cz, 0.0]) + [
            # mapping + Nav2 start when the camera mount is READY (or after 60 s anyway)
            TimerAction(period=60.0, actions=[OpaqueFunction(function=lambda ctx: start_rest())])]

    return first + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # Arduino bridge: drives the wheels; wheel odometry only as a topic (the EKF fuses it)
        Node(package='rover_hardware', executable='rover_base', output='screen',
             parameters=[base_yaml,
                         {'port': lc('port'), 'publish_tf': False, 'odom_frame': 'wheel_odom',
                          'distance_scale': dist_scale}]
                        + ([{'invert_drive': lc('invert_drive') == 'true'}] if lc('invert_drive') else []),
             remappings=[('diff_drive_controller/odom', '/wheel/odom')]),
        # encoder distance <-> ZED camera distance: corrects rover_base's distance_scale live
        Node(package='rover_navigation', executable='wheel_scale', output='screen',
             parameters=[{'start_scale': dist_scale, 'counts_per_wheel_rev': enc_cpr,
                          'wheel_radius': enc_r}],
             condition=IfCondition(LaunchConfiguration('wheel_scale'))),
        # ZED 2: images, depth, visual-inertial odometry + IMU (no TF: the EKF publishes odom)
        inc(os.path.join(zed, 'launch', 'zed_camera.launch.py'),
            {'camera_model': 'zed2', 'publish_tf': 'false', 'publish_map_tf': 'false',
             'publish_imu_tf': 'true', 'publish_urdf': 'true',
             'ros_params_override_path': override}),
        # where the camera sits (TF base_footprint -> zed_camera_link); at the start it measures
        # the tilt + height from the floor in front (auto calibration), then says READY
        mount_node,
        # arena (world) -> map: the map starts at the rover's start pose (tag_align: fixed point)
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
             arguments=['--x', sx, '--y', sy, '--z', '0', '--yaw', syaw,
                        '--frame-id', 'world', '--child-frame-id', 'map']),
        Node(package='rover_gazebo', executable='arena_marker.py',
             parameters=[{'tags_file': tags_file if tag_align else ''}]),
        # mapping + Nav2 (+ mission) start when the camera mount is READY
        RegisterEventHandler(OnProcessIO(target_action=mount_node, on_stdout=on_mount_output,
                                         on_stderr=on_mount_output)),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', zed_names.rviz_config(os.path.join(nav, 'rviz', 'nav_real.rviz'))],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        # small window with 2 sliders: driving / turning speed, changed live (also in the mission)
        Node(package='rover_navigation', executable='speed_window', output='log',
             condition=IfCondition(LaunchConfiguration('speed_window'))),
    ] + (
        [stored_map.combiner_node('/stored_map' if stored else '/vslam_map', False,
                                  known_only=known_only,
                                  stored_yaml=stored_yaml or '')]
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
        # ground point under the centre of the 4 wheels. Empty = ~/rover_maps/camera_mount.yaml
        # (measured from the floor at every start), else camera_mount.DEFAULTS (measured on
        # 23-Dec: 0.175 / 0 / 0.615 m, 19.3 deg down)
        DeclareLaunchArgument('cam_x', default_value='', description='m forward (tape)'),
        DeclareLaunchArgument('cam_y', default_value='', description='m to the left (tape)'),
        DeclareLaunchArgument('cam_z', default_value='', description='m above the ground'),
        DeclareLaunchArgument('cam_pitch', default_value='',
                              description='rad, + = tilted DOWN'),
        DeclareLaunchArgument('cam_roll', default_value='',
                              description='rad, + = tilted to the right (left side up)'),
        DeclareLaunchArgument('tag_align', default_value='false',
                              description='true = start anywhere in the Starting zone, facing any '
                                          'way: the rover turns by itself, finds the wall tags '
                                          'and faces the Excavation zone'),
        DeclareLaunchArgument('camera_window', default_value='true',
                              description='tag_align: window with the camera picture + the tags it sees'),
        # start pose in the arena (centre of the Starting zone, facing the Excavation zone)
        # (with tag_align: where the map frame sits - leave it, the walls map is drawn for it)
        DeclareLaunchArgument('start_x', default_value='1.0'),
        DeclareLaunchArgument('start_y', default_value='4.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'arena_walls.yaml')),
        DeclareLaunchArgument('new_map', default_value='true',
                              description='true = start an empty camera map, false = continue '
                                          'the map in "database"'),
        DeclareLaunchArgument('mission', default_value='false',
                              description='true = start the mission (YOUR RViz points, or '
                                          'waypoints:=zones); dig = automatic dig + dump loop '
                                          '(dig point -> P4 -> berm -> P4 -> next dig point ...)'),
        DeclareLaunchArgument('first_dig', default_value='1',
                              description='mission:=dig: dig point to start with (1 = P1)'),
        DeclareLaunchArgument('waypoints', default_value='click',
                              description='mission: click = loop YOUR points from RViz (Waypoint '
                                          'mode -> Nav2 Goal clicks -> Start Waypoint Following); '
                                          'zones = built-in excavation <-> construction loop'),
        DeclareLaunchArgument('actuator', default_value='',
                              description='mission: true = dig / dump with the linear actuator '
                                          '(empty = only with mission:=dig; false = never)'),
        DeclareLaunchArgument('run_time', default_value='0',
                              description='mission: seconds, 0 = until Ctrl+C'),
        DeclareLaunchArgument('zone_wait', default_value='0',
                              description='mission: seconds the rover stops at each point (0 = drives on)'),
        DeclareLaunchArgument('back_out', default_value='true',
                              description='mission: rover wedged next to a wall / rock (cannot '
                                          'turn) -> reverse 30 cm slowly the way it came'),
        DeclareLaunchArgument('auto_calibrate', default_value='true',
                              description='measure the camera tilt + height from the floor at '
                                          'the start (rover facing open floor)'),
        DeclareLaunchArgument('live_map', default_value='auto',
                              description='Nav2 plans on the camera map being built (obstacles '
                                          'seen during the run are remembered). auto = true'),
        DeclareLaunchArgument('stored_map', default_value='',
                              description='navigate on a saved map: name from save_map '
                                          '(~/rover_maps/<name>/) or a .db path'),
        DeclareLaunchArgument('known_only', default_value='true',
                              description='paths only on floor the camera has seen (not seen = '
                                          'obstacle; live map: the path grows as it sees more)'),
        DeclareLaunchArgument('database', default_value='auto',
                              description='camera map file. auto = ~/rover_maps/runs/run_<date>.db '
                                          '(a saved one: ~/rover_maps/<name>/<name>.db)'),
        DeclareLaunchArgument('speed_window', default_value='true',
                              description='open the speed window (2 sliders, live)'),
        DeclareLaunchArgument('speed', default_value='',
                              description='driving speed m/s (empty = 0.25 from the config, max 0.74)'),
        DeclareLaunchArgument('turn_speed', default_value='',
                              description='spin-turn speed rad/s (empty = 2.8 from the config = max)'),
        DeclareLaunchArgument('wheel_scale', default_value='true',
                              description='correct the encoder distance with the ZED camera\'s '
                                          'while driving straight (saved: ~/rover_maps/'
                                          'wheel_scale.yaml)'),
        DeclareLaunchArgument('odom_source', default_value='fused',
                              description='fused = encoders + ZED gyro + ZED camera; '
                                          'wheel_imu = encoders + ZED gyro only'),
        DeclareLaunchArgument('invert_drive', default_value='',
                              description='true = forward/back and left/right swapped (empty = '
                                          'rover_base.yaml)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
