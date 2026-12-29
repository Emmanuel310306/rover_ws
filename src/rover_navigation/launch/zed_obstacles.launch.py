"""
HANDHELD OBSTACLE TEST with the real ZED 2 (no rover needed).

    source ~/rover_ws/rover_env.sh
    ros2 launch rover_navigation zed_obstacles.launch.py

Same obstacle sensing as the rover's navigation: the depth camera fills a 3-D grid of 5 cm
"voxel blocks" (STVL, spatio-temporal voxel layer). Voxels FADE OUT after `voxel_decay` seconds
unless the camera keeps seeing them; inside the camera's view, free space clears them faster.

Try it: point the camera at a chair -> voxel blocks appear. Move the chair away (or look away)
-> the blocks fade. The grey/pink 2-D map is the costmap Nav2 would plan with.

The floor is removed by its SHAPE (obstacles_detection: level surfaces facing up = ground), so
any camera HEIGHT works - hold the camera roughly LEVEL. Green points = floor, voxels = obstacles.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_navigation import zed_names


def generate_launch_description():
    nav = get_package_share_directory('rover_navigation')
    decay = ParameterValue(LaunchConfiguration('voxel_decay'), value_type=float)

    stvl = {
        'plugin': 'spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer',
        'enabled': True, 'voxel_decay': decay, 'decay_model': 0, 'voxel_size': 0.05,
        'track_unknown_space': False, 'mark_threshold': 0, 'update_footprint_enabled': True,
        'combination_method': 1, 'origin_z': 0.0, 'publish_voxel_map': True,
        'transform_tolerance': 0.3, 'mapping_mode': False, 'map_save_duration': 60.0,
        'observation_sources': 'camera_mark camera_clear',
        'camera_mark': {
            # only the points obstacles_detection did NOT classify as floor (works at any height)
            'data_type': 'PointCloud2', 'topic': '/camera/obstacles', 'marking': True,
            'clearing': False, 'obstacle_range': 4.0,
            'min_obstacle_height': -3.0, 'max_obstacle_height': 3.0,
            'expected_update_rate': 0.0, 'observation_persistence': 0.0, 'inf_is_valid': False,
            'filter': 'voxel', 'voxel_min_points': 0, 'clear_after_reading': True},
        'camera_clear': {
            'data_type': 'PointCloud2', 'topic': '/camera/cloud', 'marking': False,
            'clearing': True, 'max_z': 4.5, 'min_z': 0.1,
            'vertical_fov_angle': 1.2, 'horizontal_fov_angle': 1.7,   # ZED 2 at HD720
            # gentle: with 15 the whole view was wiped when the camera saw no depth (window glare)
            'decay_acceleration': 2.0, 'model_type': 0},
    }
    costmap_params = {
        'use_sim_time': False, 'global_frame': 'odom', 'robot_base_frame': 'zed_camera_link',
        'rolling_window': True, 'width': 8, 'height': 8, 'resolution': 0.05,
        'update_frequency': 5.0, 'publish_frequency': 2.0, 'robot_radius': 0.15,
        'always_send_full_costmap': True,
        'plugins': ['stvl_layer', 'inflation_layer'],
        'stvl_layer': stvl,
        'inflation_layer': {'plugin': 'nav2_costmap_2d::InflationLayer',
                            'inflation_radius': 0.5, 'cost_scaling_factor': 3.0},
    }

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='false = costmap only (for testing without the ZED)'),
        DeclareLaunchArgument('voxel_decay', default_value='10.0',
                              description='seconds a voxel lives without being seen again'),

        # 1. ZED 2 at 15 fps with its own visual-inertial tracking (TF odom -> zed_camera_link).
        #    No RTAB-Map mapping here: not needed to see obstacles, and it overloaded the laptop
        #    (camera position arrived up to 1.4 s late -> glitchy costmap).
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('zed_wrapper'), 'launch', 'zed_camera.launch.py')),
            launch_arguments={'camera_model': 'zed2', 'publish_tf': 'true',
                              'publish_map_tf': 'false',
                              'ros_params_override_path':
                                  os.path.join(nav, 'config', 'zed_override.yaml')}.items())],
            condition=IfCondition(LaunchConfiguration('camera'))),
        # depth image -> 3-D points /camera/cloud (same node as the rover's vslam.launch.py)
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='camera_cloud',
             output='screen',
             parameters=[{'decimation': 2, 'voxel_size': 0.05, 'max_depth': 4.5,
                          'approx_sync': True}],
             remappings=[('depth/image', '/zed/zed_node/depth/depth_registered'),
                         ('depth/camera_info', zed_names.rgb_info()),
                         ('cloud', '/camera/cloud')]),

        # 2. floor removal by SHAPE: level surfaces with upward normals = ground, rest = obstacles.
        #    "Up" = the camera's own z axis (zed_camera_link): hold the camera roughly LEVEL
        #    (tilt < ~20 deg); any height works. (frame 'odom' would be gravity-aligned, but the
        #    ZED's moving TF arrives late -> only 0.7 Hz; zed_camera_link gives ~6 Hz.)
        #    On the rover use the rover's base frame (camera fixed and level).
        TimerAction(period=8.0, actions=[
            Node(package='rtabmap_util', executable='obstacles_detection',
                 name='obstacles_detection', output='screen',
                 parameters=[{'frame_id': 'zed_camera_link', 'wait_for_transform': 0.1,
                              'Grid/NormalsSegmentation': 'true',
                              'Grid/MaxGroundAngle': '25',       # deg from vertical = floor
                              'Grid/FlatObstacleDetected': 'true',  # table tops stay obstacles
                              'Grid/MinClusterSize': '20',
                              'Grid/ClusterRadius': '0.1',
                              'Grid/RangeMax': '4.0',
                              'Grid/MaxObstacleHeight': '0'}],
                 remappings=[('cloud', '/camera/cloud'), ('obstacles', '/camera/obstacles'),
                             ('ground', '/camera/ground')]),
        ]),

        # 3. STVL costmap (same layer as the rover's local costmap), topics under /handheld
        TimerAction(period=10.0, actions=[
            Node(package='nav2_costmap_2d', executable='nav2_costmap_2d', namespace='handheld',
                 output='screen', parameters=[costmap_params]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_handheld', namespace='handheld', output='screen',
                 parameters=[{'use_sim_time': False, 'autostart': True,
                              'node_names': ['costmap'], 'bond_timeout': 0.0}]),  # 0 = wait for the camera as long as needed
        ]),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', zed_names.rviz_config(os.path.join(nav, 'rviz', 'zed_obstacles.rviz'))],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
