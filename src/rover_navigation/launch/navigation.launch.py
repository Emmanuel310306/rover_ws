"""
Nav2: plans a path to a goal and drives there, avoiding obstacles seen by the depth camera.

    ros2 launch rover_navigation navigation.launch.py                     (simulation)
    ros2 launch rover_navigation navigation.launch.py use_sim_time:=false  (real rover)
    ros2 launch rover_navigation navigation.launch.py map:=<path>/arena_walls.yaml

Needs: TF map->odom (vslam.launch.py), odom->base_footprint, /camera/cloud.

  map_server        arena layout PGM/YAML  -> /map          (global costmap static layer)
  planner_server    path to the goal on the global costmap
  controller_server DWB follows the path   -> cmd_vel_nav
  velocity_smoother smooth speeds          -> /diff_drive_controller/cmd_vel (wheels)
  behavior_server   recoveries (turn on the spot, wait)
  bt_navigator      runs the behaviour tree (navigate_rover.xml, no reversing)
  costmaps          STVL decaying 3-D voxels from the depth camera -> <costmap>/voxel_grid (RViz)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg = get_package_share_directory('rover_navigation')
    sim = LaunchConfiguration('use_sim_time')
    params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'use_sim_time': sim, 'yaml_filename': LaunchConfiguration('map')},
        convert_types=True), allow_substs=True)
    wheels = '/diff_drive_controller/cmd_vel'

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        # Default: WALLS ONLY. The zones never move, but the rocks can: rocks are found live by
        # the depth camera (voxel + obstacle layers). arena_layout.yaml also contains the rocks.
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'arena_walls.yaml'),
                              description='arena map YAML (arena_walls = walls only [default], '
                                          'arena_layout = walls + rocks of the Gazebo world)'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', wheels)]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params], remappings=[('cmd_vel', wheels)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen',
             parameters=[params, {'default_nav_to_pose_bt_xml':
                                  os.path.join(pkg, 'config', 'navigate_rover.xml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', parameters=[params]),
        # (voxel blocks: STVL publishes them itself as /local_costmap/voxel_grid and
        #  /global_costmap/voxel_grid point clouds, shown in RViz as 5 cm boxes)
    ])
