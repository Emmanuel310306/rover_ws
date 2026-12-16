"""
DIGITAL TWIN: real rover (Arduino Mega + encoders)  ->  RViz  +  Gazebo

    ros2 launch rover_hardware twin.launch.py
    ros2 launch rover_hardware twin.launch.py port:=/dev/ttyACM1

  * RViz  shows the REAL rover: real encoder ticks / rpm / metres, wheels turn, model moves.
  * Gazebo shows a copy: its wheels turn at the same speed as the real wheels.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import subprocess

from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


# The twin's Gazebo talks on its own private channel, so a Gazebo window left open from an
# earlier run (same world name "arena") cannot mix with it. Without this, two Gazebos fight and
# the window you look at may show a rover that nothing is driving.
GZ_PARTITION = 'rover_twin'


def warn_old_gazebo(context):
    try:
        old = subprocess.run(['pgrep', '-af', 'gz sim'], capture_output=True, text=True).stdout
    except OSError:
        return []
    # keep only real Gazebo processes ("gz sim ..." or "ruby .../gz sim ..."), not shells/pgrep
    old = [l for l in old.splitlines()
           if len(l.split(None, 1)) == 2 and l.split(None, 1)[1].startswith(('gz sim', 'ruby'))]
    if not old:
        return []
    bar = '!' * 78
    return [LogInfo(msg=f'\n{bar}\n  ANOTHER GAZEBO IS ALREADY RUNNING (from an earlier run):\n'
                        + '\n'.join('    ' + l[:90] for l in old) +
                        '\n  Close it (Ctrl+C in its terminal, or:  pkill -f "gz sim"  ) and start'
                        ' this again.\n  Two Gazebos at once = the rover may not move in Gazebo.\n'
                        f'{bar}\n')]


def spawn_twin(context):
    desc = get_package_share_directory('rover_description')
    urdf = xacro.process_file(
        os.path.join(desc, 'urdf', 'rover.urdf.xacro'),
        mappings={'controllers_file': os.path.join(desc, 'config', 'twin_controllers.yaml'),
                  'twin': 'true'},
    ).toxml()
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-string', urdf, '-name', 'rover',
                            '-x', x, '-y', y, '-z', '0.02', '-Y', yaw])
    wheel_ctrl = Node(package='controller_manager', executable='spawner',
                      arguments=['wheel_velocity_controller',
                                 '--controller-manager', '/controller_manager'])
    return [spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[wheel_ctrl]))]


def generate_launch_description():
    desc = get_package_share_directory('rover_description')
    hw = get_package_share_directory('rover_hardware')
    gz = get_package_share_directory('rover_gazebo')
    world = os.path.join(gz, 'worlds', 'arena.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='4.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without window'),
        OpaqueFunction(function=warn_old_gazebo),

        # ---- REAL rover: Arduino bridge, encoder display, RViz ----
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(hw, 'launch', 'robot.launch.py')),
            launch_arguments={'port': LaunchConfiguration('port'),
                              'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                              'yaw': LaunchConfiguration('yaw'),
                              'rviz': LaunchConfiguration('rviz')}.items()),

        # ---- GAZEBO copy ----
        SetEnvironmentVariable('GZ_PARTITION', GZ_PARTITION),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gz, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': PythonExpression(
                ["'-r -v 2 ", world, "' + (' -s' if '", LaunchConfiguration('headless'), "' == 'true' else '')"]),
                'on_exit_shutdown': 'true'}.items()),
        OpaqueFunction(function=spawn_twin),
        Node(package='rover_hardware', executable='twin_bridge', output='screen',
             parameters=[{'start_x': ParameterValue(LaunchConfiguration('x'), value_type=float),
                          'start_y': ParameterValue(LaunchConfiguration('y'), value_type=float),
                          'start_yaw': ParameterValue(LaunchConfiguration('yaw'), value_type=float)}]),
        # ROS /twin/cmd_vel -> Gazebo VelocityControl (moves the Gazebo rover like the real one)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             arguments=['/twin/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        '/model/rover/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
             remappings=[('/model/rover/pose', '/twin/gazebo_pose')]),
    ])
