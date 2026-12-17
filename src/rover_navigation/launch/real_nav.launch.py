"""
REAL ROVER: camera navigation with the ZED 2 + Arduino Mega. One command:

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation real_nav.launch.py
    ros2 launch rover_navigation real_nav.launch.py port:=/dev/ttyACM1 cam_x:=0.20 cam_z:=0.55

Then (2nd terminal):  ros2 run rover_navigation go_to_zone excavation      (one goal)
                 or:  ros2 run rover_navigation mission                    (cycles until Ctrl+C)

BEFORE starting: rover in the STARTING ZONE centre, FACING the EXCAVATION ZONE; Arduino Serial
Monitor CLOSED (only one program can use the USB port).

  Arduino (rover_base.ino) <-USB-> rover_base : drives the wheels, wheel speed (no position TF)
  ZED 2 (zed_wrapper)                          : colour + depth + visual-INERTIAL odometry
                                                 TF zed_odom -> zed_camera_link
  static TF odom -> zed_odom                   : camera mount offset (rover centre starts at 0,0)
  static TF zed_camera_link -> base_footprint  : where the camera is mounted (cam_x/y/z/pitch)
  RTAB-Map (vslam.launch.py)                   : 3-D map, place recognition -> TF map -> odom
  obstacles_detection + STVL (Nav2 costmaps)   : rocks from the depth camera (floor removed)
  Nav2 (navigation.launch.py)                  : walls map (transparent walls!) + path + steering
  world -> map = start pose                    : zones in arena metres (go_to_zone / mission)

STOP: Ctrl+C here stops everything; the Arduino stops the motors 0.5 s after the last command.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

Z = '/zed/zed_node/'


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
    # inverse of the mount: zed_camera_link -> base_footprint (ZED publishes odom -> zed_camera_link)
    ix = -cx * math.cos(cp) + cz * math.sin(cp)
    iz = -cx * math.sin(cp) - cz * math.cos(cp)

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'rover.urdf.xacro')]), value_type=str)
    sx, sy, syaw = lc('start_x'), lc('start_y'), lc('start_yaw')

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # Arduino bridge: drives the wheels; wheel odometry only as a topic (camera gives the pose)
        Node(package='rover_hardware', executable='rover_base', output='screen',
             parameters=[os.path.join(hw, 'config', 'rover_base.yaml'),
                         {'port': lc('port'), 'publish_tf': False, 'odom_frame': 'wheel_odom'}]),
        # ZED 2: images, depth, visual-inertial odometry (TF odom -> zed_camera_link)
        inc(os.path.join(zed, 'launch', 'zed_camera.launch.py'),
            {'camera_model': 'zed2', 'publish_tf': 'true', 'publish_map_tf': 'false',
             'publish_urdf': 'true', 'ros_params_override_path': override}),
        Node(package='tf2_ros', executable='static_transform_publisher', name='odom_to_zed_odom',
             arguments=['--x', str(cx), '--y', str(cy), '--z', str(cz),
                        '--frame-id', 'odom', '--child-frame-id', 'zed_odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
             arguments=['--x', str(ix), '--y', str(-cy), '--z', str(iz), '--pitch', str(-cp),
                        '--frame-id', 'zed_camera_link', '--child-frame-id', 'base_footprint']),
        # arena (world) -> map: the map starts at the rover's start pose
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
             arguments=['--x', sx, '--y', sy, '--z', '0', '--yaw', syaw,
                        '--frame-id', 'world', '--child-frame-id', 'map']),
        Node(package='rover_gazebo', executable='arena_marker.py'),
        # VSLAM on top of the ZED odometry, + depth points, floor removal (obstacles)
        TimerAction(period=12.0, actions=[inc(os.path.join(nav, 'launch', 'vslam.launch.py'), {
            'use_sim_time': 'false', 'visual_odometry': 'false',
            'base_frame': 'base_footprint', 'odom_frame': 'odom', 'force_3dof': 'true',
            'new_map': lc('new_map'),
            'rgb_topic': Z + 'rgb/color/rect/image',
            'depth_topic': Z + 'depth/depth_registered',
            'camera_info_topic': Z + 'rgb/color/rect/camera_info'})]),
        # Nav2 with the walls map
        TimerAction(period=16.0, actions=[inc(os.path.join(nav, 'launch', 'navigation.launch.py'),
                                              {'use_sim_time': 'false', 'map': lc('map')})]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav_real.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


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
        DeclareLaunchArgument('new_map', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
