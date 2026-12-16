"""
REAL ROVER: laptop + Arduino Mega.  Same topics/RViz as the simulation.

    ros2 launch rover_hardware robot.launch.py
    ros2 launch rover_hardware robot.launch.py port:=/dev/ttyACM1 rviz:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def generate_launch_description():
    desc = get_package_share_directory('rover_description')
    hw = get_package_share_directory('rover_hardware')
    gz = get_package_share_directory('rover_gazebo')
    enc_cfg = os.path.join(get_package_share_directory('rover_encoders'), 'config', 'encoders.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'rover.urdf.xacro')]), value_type=str)
    x, y, yaw = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('yaw')
    # ONE place for the real rover's calibration: config/rover_base.yaml.
    # The RViz encoder text (encoder_monitor) uses the same numbers.
    with open(os.path.join(hw, 'config', 'rover_base.yaml')) as f:
        rb = yaml.safe_load(f)['rover_base']['ros__parameters']
    same_as_rover_base = {k: rb[k] for k in ('wheel_radius', 'counts_per_motor_rev', 'gear_ratio')}

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='1.0', description='start x in arena'),
        DeclareLaunchArgument('y', default_value='4.0', description='start y in arena'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='rover_hardware', executable='rover_base', output='screen',
             parameters=[os.path.join(hw, 'config', 'rover_base.yaml'),
                         {'port': LaunchConfiguration('port')}]),
        Node(package='rover_encoders', executable='encoder_monitor', output='screen',
             parameters=[enc_cfg, same_as_rover_base]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', x, '--y', y, '--z', '0', '--yaw', yaw,
                        '--frame-id', 'world', '--child-frame-id', 'odom']),
        Node(package='rover_gazebo', executable='arena_marker.py'),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(gz, 'rviz', 'sim.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
