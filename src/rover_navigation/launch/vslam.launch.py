"""
VSLAM with the stereo DEPTH camera (RTAB-Map, RGB-D mode).

    ros2 launch rover_navigation vslam.launch.py                     (simulation topics)
    ros2 launch rover_navigation vslam.launch.py localization:=true  (re-use the saved map)

What it does
  * rgbd_sync       : packs colour image + depth image + camera_info into one /rgbd_image
  * rgbd_odometry   : VISUAL ODOMETRY. Tracks floor/wall features from frame to frame (~15 Hz)
                      and measures how the rover moved -> TF odom -> base_footprint, topic /odom.
                      (A skid-steer rover slides sideways when it turns, so the wheels cannot
                      measure turning well - the camera can.)
  * rtabmap         : VISUAL SLAM. Builds the map, recognises places it has seen before
                      (loop closure) and removes drift -> TF map -> odom and the 2-D map /map.
  * point_cloud_xyz : depth image -> 3-D points /camera/cloud, used by Nav2 to see obstacles.
  * obstacles_detection : rocks / bricks (things sticking UP from the floor) -> /camera/obstacles
  * pit_detector    : pit holes (points BELOW the floor) + low obstacles too small for
                      obstacles_detection (a brick lying flat) -> /camera/hazards

The map database is saved to ~/.ros/rover_vslam.db
  new_map:=true  (default) starts a fresh map each launch
  localization:=true       does not change the map, only finds the rover in it
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    sim = lc('use_sim_time') == 'true'
    localization = lc('localization') == 'true'
    new_map = lc('new_map') == 'true' and not localization
    rgb, depth, info = lc('rgb_topic'), lc('depth_topic'), lc('camera_info_topic')
    vo = lc('visual_odometry') == 'true'
    base = lc('base_frame')
    # tag_align: 'odom' (camera odometry) runs first, 'slam' (map) only once the start pose is known
    stage = lc('stage')
    do_odom, do_slam = stage in ('all', 'odom'), stage in ('all', 'slam')
    flat = lc('force_3dof')            # 'true' = ground rover (x, y, yaw only)
    # wall_matching: the rover's position on the FIXED arena map comes from matching a wall-height
    # slice of the depth camera (above the rocks) against the walls map (AMCL). RTAB-Map then only
    # builds the 3-D map on top and does not publish map->odom.
    walls = lc('wall_matching') == 'true'
    # exact_odometry (simulation demo, sim_nav true_position:=true): the odometry is the TRUE
    # pose - RTAB-Map only draws the map, never moves the rover (no map->odom, no place matching)
    exact = lc('exact_odometry') == 'true'

    rtab_params = {
        'use_sim_time': sim,
        'frame_id': base,
        # odometry from TF odom_frame -> base_frame: visual odometry (+ wheels while it is lost),
        # or on the real rover the EKF (wheels + ZED gyro + ZED camera).
        # NOT the /odom topic: when vo_watchdog restarts a lost visual odometry, the first /odom
        # message has a huge variance and RTAB-Map then starts a NEW, separate map ("Odometry is
        # reset ... Increment map id") -> the rover's map position jumped metres (23-Dec sim:
        # 12 restarts = 12 maps, rover boxed in). Through TF the restart is seamless.
        'odom_frame_id': lc('odom_frame'),
        'subscribe_odom_info': vo,
        'approx_sync': not vo,
        'map_frame_id': 'map',
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_rgbd': True,
        'publish_tf': not walls and not exact,  # wall_matching: AMCL publishes map->odom
        'wait_for_transform': 0.3,
        'database_path': os.path.expanduser(lc('database')),
        'qos_image': 1,
        # ---- RTAB-Map parameters (all strings) ----
        'Reg/Strategy': '0',                     # 0 = visual features
        'Reg/Force3DoF': flat,                   # ground rover: x, y, yaw only
        'Vis/MinInliers': '20',                  # place matches need >= 20 points
        'Vis/MaxFeatures': '800',
        'RGBD/NeighborLinkRefining': 'true',     # correct wheel odometry with the camera
        'RGBD/ProximityBySpace': 'true',
        'RGBD/AngularUpdate': '0.05',
        'RGBD/LinearUpdate': '0.05',
        'RGBD/OptimizeMaxError': '3.0',
        # NOTE: RGBD/MaxLoopClosureDistance is left OFF on purpose. It limits the distance between
        # the rover and the recognised place (not the size of the correction), so it rejected
        # the correct 3 m re-localizations that fix visual-odometry drift (16-Dec test).
        # Wrong matches are caught by RGBD/OptimizeMaxError above.
        'Rtabmap/DetectionRate': '2',            # Hz
        'Optimizer/GravitySigma': '0' if flat == 'true' else '0.3',
        'Grid/Sensor': '1',                      # occupancy grid from the depth image
        'Grid/RangeMax': '4.0',                  # far floor is the least accurate
        'Grid/CellSize': '0.05',
        'Grid/RayTracing': 'true',
        'Grid/MaxGroundHeight': '0.05',
        'Grid/MaxObstacleHeight': lc('max_obstacle_height'),
        # 3-D map: 'true' keeps the coloured 3-D points (handheld test); the rover only needs 2-D
        'Grid/3D': lc('grid_3d'),
        'Mem/IncrementalMemory': 'false' if localization else 'true',
        'Mem/InitWMWithAllNodes': 'true' if localization else 'false',
    }
    if exact:
        rtab_params.update({'Kp/MaxFeatures': '-1',              # no place recognition
                            'RGBD/ProximityBySpace': 'false',
                            'RGBD/NeighborLinkRefining': 'false'})

    return ([
        Node(package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync', output='screen',
             parameters=[{'use_sim_time': sim, 'approx_sync': True,
                          'approx_sync_max_interval': 0.05, 'qos': 1}],
             remappings=[('rgb/image', rgb), ('depth/image', depth),
                         ('rgb/camera_info', info), ('rgbd_image', '/rgbd_image')]),
    ] if do_odom else []) + ([

        Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
             output='screen',
             parameters=[{'use_sim_time': sim, 'frame_id': base,
                          'odom_frame_id': 'odom', 'publish_tf': True,
                          # wheel odometry as motion guess; VO publishes the correction
                          # odom -> wheel_odom (keeps moving on wheels if tracking drops)
                          'guess_frame_id': lc('wheel_odom_frame'),
                          'subscribe_rgbd': True, 'wait_for_transform': 0.3,
                          'Reg/Force3DoF': flat, 'Odom/Strategy': '0',     # frame-to-map
                          # >= 20 matched points, else "lost" (wheels + watchdog take over):
                          # 10-point matches near walls/corners were sometimes WRONG -> 3 m jumps
                          'Vis/MinInliers': '20', 'Vis/MaxFeatures': '1000',
                          'Odom/ResetCountdown': '0'}],
             remappings=[('rgbd_image', '/rgbd_image'), ('odom', '/odom')]),
        # restarts visual odometry at the current position if it stays lost
        Node(package='rover_navigation', executable='vo_watchdog', name='vo_watchdog',
             output='screen', parameters=[{'use_sim_time': sim, 'base_frame': base}]),
        ] if vo and do_odom else []) + ([

        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
             parameters=[rtab_params],
             # RTAB-Map's own 2-D map -> /vslam_map (/map is the arena layout from map_server)
             remappings=[('rgbd_image', '/rgbd_image'), ('map', '/vslam_map'), ('odom', '/odom')],
             arguments=['-d'] if new_map else []),

        # depth image -> obstacle points for Nav2 (works the same for the real camera)
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='camera_cloud',
             output='screen',
             parameters=[{'use_sim_time': sim, 'decimation': 2, 'voxel_size': 0.05,
                          'max_depth': 4.5, 'approx_sync': False}],
             remappings=[('depth/image', depth), ('depth/camera_info', info),
                         ('cloud', '/camera/cloud')]),

        # floor removal by SHAPE (level surfaces facing up = ground, the rest = obstacles):
        # robust on uneven sand / when the rover pitches, unlike a pure height cut.
        # "Up" = base_frame (the camera is fixed on the rover). Nav2 marks /camera/obstacles.
        Node(package='rtabmap_util', executable='obstacles_detection',
             name='obstacles_detection', output='screen',
             parameters=[{'use_sim_time': sim, 'frame_id': base, 'wait_for_transform': 0.1,
                          'Grid/NormalsSegmentation': 'true',
                          'Grid/MaxGroundAngle': '25',          # deg from vertical = ground
                          'Grid/FlatObstacleDetected': 'true',
                          'Grid/MinClusterSize': '20',
                          'Grid/ClusterRadius': '0.1',
                          'Grid/RangeMax': '4.5',
                          'Grid/MaxObstacleHeight': '0'}],
             remappings=[('cloud', '/camera/cloud'), ('obstacles', '/camera/obstacles'),
                         ('ground', '/camera/ground')]),

        # PIT HOLES (points BELOW the floor) + LOW obstacles (5-40 cm, e.g. a flat brick)
        # -> /camera/hazards (Nav2 marks them like rocks)
        Node(package='rover_navigation', executable='pit_detector', name='pit_detector',
             output='screen', parameters=[{'use_sim_time': sim, 'base_frame': base}]),
    ] if do_slam else []) + (wall_matching_nodes(sim, base, depth, info, lc)
                            if walls and do_slam else [])


def wall_matching_nodes(sim, base, depth, info, lc):
    """Compare the FIXED arena map with what the depth camera sees -> rover position on the map.

    1. long-range depth points (walls can be ~9 m away)
    2. keep only a horizontal slice at WALL height, above the rocks (0.35 m) -> fake laser /scan
    3. AMCL matches that scan to the walls map (/map from map_server) -> TF map -> odom
       Start pose is known (rover always starts in the Starting zone facing the Excavation zone):
       the map frame IS that start pose, so AMCL starts at (0, 0, 0).
    """
    return [
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='wall_cloud',
             output='screen',
             parameters=[{'use_sim_time': sim, 'decimation': 4, 'voxel_size': 0.05,
                          'max_depth': 8.0, 'approx_sync': False}],
             remappings=[('depth/image', depth), ('depth/camera_info', info),
                         ('cloud', '/camera/wall_cloud')]),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='wall_scan', output='screen',
             parameters=[{'use_sim_time': sim, 'target_frame': base, 'transform_tolerance': 0.2,
                          'min_height': float(lc('wall_slice_min')),   # above the rocks
                          'max_height': float(lc('wall_slice_max')),
                          'angle_min': -1.0, 'angle_max': 1.0, 'angle_increment': 0.0087,
                          'scan_time': 0.1, 'range_min': 0.4, 'range_max': 8.0,
                          'use_inf': True, 'inf_epsilon': 1.0}],
             remappings=[('cloud_in', '/camera/wall_cloud'), ('scan', '/scan')]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[{
                 'use_sim_time': sim,
                 'base_frame_id': base, 'odom_frame_id': lc('odom_frame'), 'global_frame_id': 'map',
                 'scan_topic': '/scan', 'map_topic': '/map', 'first_map_only': True,
                 'robot_model_type': 'nav2_amcl::DifferentialMotionModel',
                 # odometry (camera) is good -> small motion noise
                 'alpha1': 0.1, 'alpha2': 0.1, 'alpha3': 0.1, 'alpha4': 0.1, 'alpha5': 0.1,
                 'laser_model_type': 'likelihood_field', 'laser_likelihood_max_dist': 1.0,
                 'laser_min_range': 0.4, 'laser_max_range': 8.0, 'max_beams': 80,
                 'z_hit': 0.8, 'z_short': 0.05, 'z_max': 0.05, 'z_rand': 0.1, 'sigma_hit': 0.1,
                 'min_particles': 300, 'max_particles': 1500, 'pf_err': 0.05, 'pf_z': 0.99,
                 'recovery_alpha_fast': 0.0, 'recovery_alpha_slow': 0.0,
                 'resample_interval': 1, 'update_min_d': 0.05, 'update_min_a': 0.05,
                 # map->odom stamped valid 1.5 s ahead: the depth->scan->AMCL chain lags ~1 s
                 'tf_broadcast': True, 'transform_tolerance': 1.5, 'save_pose_rate': 0.5,
                 'set_initial_pose': True, 'always_reset_initial_pose': False,
                 'initial_pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': ['amcl'],
                          'bond_timeout': 10.0}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('wheel_odom_frame', default_value='wheel_odom',
                              description='TF frame of the wheel odometry (guess for VO)'),
        DeclareLaunchArgument('exact_odometry', default_value='false',
                              description='simulation demo only: the odometry is the true pose '
                                          '(RTAB-Map only draws the map)'),
        DeclareLaunchArgument('visual_odometry', default_value='true',
                              description='false = use odometry from TF odom_frame -> base_frame '
                                          '(wheels, or the ZED camera\'s own tracking)'),
        # wall_matching stays OFF for the real arena: its walls are TRANSPARENT, the depth camera
        # sees the room behind them, so matching against the walls map would give wrong positions.
        # (Tested 16-Dec in Gazebo with solid walls: 4 cycles then stuck, vs 5 clean cycles with
        #  RTAB-Map.) Kept only for arenas with solid, visible walls.
        DeclareLaunchArgument('wall_matching', default_value='false',
                              description='true = position from matching the depth camera to '
                                          'the fixed arena WALLS map (AMCL); false = RTAB-Map. '
                                          'Only for SOLID walls'),
        DeclareLaunchArgument('wall_slice_min', default_value='0.45',
                              description='m: wall slice bottom, above the rocks (0.35 m)'),
        DeclareLaunchArgument('wall_slice_max', default_value='1.2',
                              description='m: wall slice top, below the wall top'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint',
                              description='frame that moves (rover base, or the camera if handheld)'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('grid_3d', default_value='false',
                              description='true = coloured 3-D map in /cloud_map (handheld test)'),
        DeclareLaunchArgument('max_obstacle_height', default_value='1.2',
                              description='m above the base; 0 = no limit'),
        DeclareLaunchArgument('force_3dof', default_value='true',
                              description='true = ground rover (x, y, yaw); false = handheld 6-DoF'),
        DeclareLaunchArgument('new_map', default_value='true'),
        DeclareLaunchArgument('stage', default_value='all',
                              description='all, or only odom / slam (used by tag_align)'),
        DeclareLaunchArgument('database', default_value='~/.ros/rover_vslam.db'),
        # camera topics (simulation defaults; change for the real camera driver)
        DeclareLaunchArgument('rgb_topic', default_value='/stereo/left/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/stereo/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/stereo/left/camera_info'),
        OpaqueFunction(function=nodes),
    ])
