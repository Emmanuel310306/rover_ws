"""
Step 1: Arena in Gazebo Harmonic + rover spawned at the CENTRE OF THE STARTING ZONE,
        diff-drive control of the 4 DC motors, simulated wheel encoders, RViz.

    ros2 launch rover_gazebo sim.launch.py
    ros2 launch rover_gazebo sim.launch.py x:=1.0 y:=4.0 yaw:=0.0 rviz:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            AppendEnvironmentVariable, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Centre of the Starting Zone in the arena frame (see worlds/arena.sdf header)
START_X, START_Y, START_YAW = '1.0', '4.0', '0.0'   # yaw 0 = facing the Excavation Zone (+x)


def generate_launch_description():
    desc_pkg = get_package_share_directory('rover_description')
    gz_pkg = get_package_share_directory('rover_gazebo')
    # world:=<file in rover_gazebo/worlds>  (default arena.sdf)
    world = PythonExpression(["'", os.path.join(gz_pkg, 'worlds', ''), "' + '",
                              LaunchConfiguration('world'), "'"])
    xacro_file = os.path.join(desc_pkg, 'urdf', 'rover.urdf.xacro')

    x, y, yaw = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('yaw')
    use_rviz = LaunchConfiguration('rviz')

    # slam:=true -> wheel odometry without TF (visual odometry provides odom->base_footprint)
    controllers = PythonExpression(["'", os.path.join(desc_pkg, 'config', ''), "' + ('controllers_vslam.yaml' if '",
                                    LaunchConfiguration('slam'), "' == 'true' else 'controllers.yaml')"])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' controllers_file:=', controllers, ' bucket:=true']),
        value_type=str)

    # Let Gazebo find package://rover_description/... meshes and model://arena
    set_res_path = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_pkg)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gz_pkg, 'models')),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression(
            ["'-r -v 3 ", world, "' + (' -s --headless-rendering' if '", LaunchConfiguration('headless'), "' == 'true' else '')"]),
            'on_exit_shutdown': 'true'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'rover',
                   '-x', x, '-y', y, '-z', '0.02', '-Y', yaw],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(gz_pkg, 'config', 'gz_bridge.yaml'),
                     'use_sim_time': True}],
    )

    jsb_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )
    diff_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
    )

    # odom starts where the robot was spawned -> world->odom = spawn pose.
    # slam:=true (VSLAM navigation): the SLAM map starts at the spawn pose instead ->
    # world->map = spawn pose, and RTAB-Map publishes map->odom.
    slam = LaunchConfiguration('slam')
    world_to_odom = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', x, '--y', y, '--z', '0', '--yaw', yaw,
                   '--frame-id', 'world', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
        condition=UnlessCondition(slam),
    )
    world_to_map = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', LaunchConfiguration('map_x'), '--y', LaunchConfiguration('map_y'),
                   '--z', '0', '--yaw', LaunchConfiguration('map_yaw'),
                   '--frame-id', 'world', '--child-frame-id', 'map'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(slam),
    )

    enc_cfg = os.path.join(get_package_share_directory('rover_encoders'), 'config', 'encoders.yaml')
    # encoder_sim = stand-in for the microcontroller (wheel angle -> quadrature counts)
    encoder_sim = Node(package='rover_encoders', executable='encoder_sim', output='screen',
                       parameters=[enc_cfg, {'use_sim_time': True}],
                       condition=UnlessCondition(slam))   # not needed for navigation (saves CPU)
    # encoder_monitor = counts -> rpm / distance / RViz text (same node on the real robot)
    encoder_monitor = Node(package='rover_encoders', executable='encoder_monitor', output='screen',
                           parameters=[enc_cfg, {'use_sim_time': True}],
                           condition=UnlessCondition(slam))

    # the linear actuator + digging bucket at the front (rover.bucket.xacro): answers
    # /actuator/command like the real Arduino and moves the bucket (extend = curls up, scoops)
    sim_actuator = Node(package='rover_gazebo', executable='sim_actuator.py', output='screen',
                        parameters=[{'use_sim_time': True,
                                     'stroke_time': ParameterValue(
                                         LaunchConfiguration('actuator_time'), value_type=float)}])

    arena_marker = Node(package='rover_gazebo', executable='arena_marker.py',
                        parameters=[{'use_sim_time': True,
                                     'tags_file': ParameterValue(LaunchConfiguration('tags_file'),
                                                                 value_type=str)}])

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(gz_pkg, 'rviz', 'sim.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value=START_X, description='spawn x (arena frame)'),
        DeclareLaunchArgument('y', default_value=START_Y, description='spawn y (arena frame)'),
        DeclareLaunchArgument('yaw', default_value=START_YAW, description='spawn yaw [rad]'),
        # where the 'map' frame sits (default: at the rover; tag_align: fixed in the arena)
        DeclareLaunchArgument('map_x', default_value=x),
        DeclareLaunchArgument('map_y', default_value=y),
        DeclareLaunchArgument('map_yaw', default_value=yaw),
        DeclareLaunchArgument('tags_file', default_value='', description='show the start tags in RViz'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('actuator_time', default_value='50.0',
                              description='s for one full bucket stroke (real actuator: 50)'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server only (no GUI)'),
        DeclareLaunchArgument('world', default_value='arena.sdf',
                              description='world file in rover_gazebo/worlds'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true = map frame from VSLAM (used by rover_navigation)'),
        *set_res_path,
        gazebo, rsp, bridge, spawn, world_to_odom, world_to_map, arena_marker, encoder_sim,
        encoder_monitor, rviz, sim_actuator,
        # start controllers only after the robot exists in Gazebo
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner, on_exit=[diff_spawner])),
    ])
