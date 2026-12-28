"""my_first.launch.py - a LAUNCH FILE: ONE command starts THREE programs with settings.

    ros2 launch ~/rover_ws/tutorial/examples/my_first.launch.py
    ros2 launch ~/rover_ws/tutorial/examples/my_first.launch.py colour:=250     # an ARGUMENT
Ctrl+C stops all three.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.abspath(__file__))       # the folder of this file


def generate_launch_description():                      # ros2 launch calls this function
    return LaunchDescription([
        # 1. an ARGUMENT you can give on the command line:  colour:=250
        DeclareLaunchArgument('colour', default_value='150',
                              description='red part of the turtle background, 0-255'),
        # 2. a NODE from an installed package, with a PARAMETER taken from the argument
        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim',
             parameters=[{'background_r': ParameterValue(LaunchConfiguration('colour'),
                                                         value_type=int)}]),
        # 3. + 4. our two example programs (plain Python files, not in a package)
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'talker.py')], output='screen'),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'listener.py')], output='screen'),
    ])
