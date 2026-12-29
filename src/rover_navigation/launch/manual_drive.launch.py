"""
BACKUP: drive the REAL rover BY HAND, looking through the ZED camera, and move the LINEAR
ACTUATOR by hand. One command:

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation manual_drive.launch.py

Starts ONLY: the Arduino link (rover_base: wheels + actuator), the ZED camera (picture only: no
depth, no tracking -> light for the laptop) and a window with the CAMERA PICTURE + keyboard
driving + actuator buttons (drive_camera).
No mapping, no Nav2, no mission - nothing of real_nav.launch.py runs or changes.

In the window (click into it first), HOLD a key - the rover stops when you let go:
    Up / W  forward      Down / S  backward      Left / A  spin left      Right / D  spin right
    + / -   faster / slower (or the sliders under the picture)
Linear actuator - PRESS once, it then moves by itself (the whole 50 s + 2 s):
    E  extend (out)      R  retract (in)      X  stop the actuator   (or the buttons)
    Space / red STOP ALL button = stop wheels AND actuator
The actuator position (0 % = in, 100 % = out, estimated by time) is shown on the picture.
(The Arduino restarts when this starts, so it shows 0 % at first - a full E / R still runs to
the end.)

OPTIONS
  speed:=0.4        start speed m/s (default 0.3, max 0.74)    turn_speed:=1.5   rad/s (max 2.8)
  port:=/dev/ttyACM1  Arduino USB port
  camera:=false     no ZED (keyboard window only, e.g. camera not plugged in)

Do NOT run it at the same time as real_nav.launch.py (both want the Arduino and the camera).
While real_nav runs WITHOUT mission:=true you can instead open only the window:
    ros2 run rover_navigation drive_camera
(the window's actuator keys then also work - but NOT while mission:=true runs.)
STOP: close the window or Ctrl+C here (wheels stop, a moving actuator is stopped; the Arduino also
stops the wheels 0.5 s after the last command).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, \
    OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    hw = get_package_share_directory('rover_hardware')
    actions = [
        # Arduino: wheels (+ wheel odometry, not needed here)
        Node(package='rover_hardware', executable='rover_base', output='screen',
             parameters=[os.path.join(hw, 'config', 'rover_base.yaml'), {'port': lc('port')}]),
        # camera picture + keyboard driving window
        # (closing the window ends the whole manual mode)
        Node(package='rover_navigation', executable='drive_camera', output='screen',
             parameters=[{'speed': float(lc('speed')), 'turn_speed': float(lc('turn_speed'))}],
             on_exit=Shutdown(reason='drive window closed')),
    ]
    if lc('camera') == 'true':
        # ZED: pictures only (no depth / no tracking: much less work for the laptop)
        override = os.path.expanduser('~/.ros/zed_manual_override.yaml')
        os.makedirs(os.path.dirname(override), exist_ok=True)
        with open(override, 'w') as f:
            f.write('# written by manual_drive.launch.py - picture only\n'
                    '/**:\n  ros__parameters:\n'
                    '    general:\n      grab_frame_rate: 15\n      pub_resolution: \'NATIVE\'\n'
                    "    depth:\n      depth_mode: 'NONE'\n"
                    '    pos_tracking:\n      pos_tracking_enabled: false\n')
        zed = get_package_share_directory('zed_wrapper')
        actions.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(zed, 'launch', 'zed_camera.launch.py')),
            launch_arguments={'camera_model': 'zed2', 'publish_tf': 'false',
                              'publish_map_tf': 'false', 'publish_imu_tf': 'false',
                              'ros_params_override_path': override}.items())]))
    print('[manual_drive] BACKUP manual driving: click the camera window, HOLD arrows / W A S D '
          '(+ / - = speed). Actuator: E = extend, R = retract, X = stop. Space = STOP ALL. '
          'real_nav is NOT running.')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0', description='Arduino USB port'),
        DeclareLaunchArgument('speed', default_value='0.3', description='start speed m/s'),
        DeclareLaunchArgument('turn_speed', default_value='1.5', description='spin speed rad/s'),
        DeclareLaunchArgument('camera', default_value='true', description='false = no ZED'),
        OpaqueFunction(function=setup),
    ])
