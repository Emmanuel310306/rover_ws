"""
Helpers for navigating on a STORED camera map (used by real_nav.launch.py and sim_nav.launch.py).

    1. MAP:      drive around (keyboard or RViz goals) with the normal launch, Ctrl+C, then
                     ros2 run rover_navigation save_map my_map
    2. NAVIGATE: ros2 launch rover_navigation real_nav.launch.py stored_map:=my_map
                 -> RTAB-Map LOCALIZATION mode on my_map.db (finds the rover in the stored map,
                    does not change it), Nav2 plans on my_map.yaml (what the camera saw) PLUS the
                    arena walls map (transparent walls the camera cannot see), click "Nav2 Goal".
"""
import copy
import os
import subprocess

from launch_ros.actions import Node

MAPS = os.path.expanduser('~/rover_maps')


def resolve(name):
    """'last' | 'my_map' | ~/rover_maps/my_map | .../my_map.db  ->  (db path, 2-D map yaml path).
    'last' = the newest stored run (~/rover_maps/runs/latest.db)."""
    p = os.path.expanduser(name)
    if name == 'last':
        latest = os.path.join(MAPS, 'runs', 'latest.db')
        if not os.path.exists(latest):
            raise RuntimeError('stored_map:=last but no stored run yet (drive once with real_nav)')
        p = os.path.realpath(latest)
    if p.endswith('.db'):
        db = p
    elif os.path.isdir(p):
        db = os.path.join(p, os.path.basename(os.path.normpath(p)) + '.db')
    else:
        db = os.path.join(MAPS, name, name + '.db')
    yaml_file = db[:-3] + '.yaml'
    if os.path.isfile(db) and not os.path.isfile(yaml_file):     # older run: make the 2-D map now
        print(f'[stored_map] creating the 2-D map from {db} ...', flush=True)
        subprocess.run(['rtabmap-export', '--map', '--opt', '2', '--output_dir', os.path.dirname(db),
                        '--output', os.path.basename(db)[:-3], db], capture_output=True)
    missing = [f for f in (db, yaml_file) if not os.path.isfile(f)]
    if missing:
        have = sorted(d for d in os.listdir(MAPS) if os.path.isdir(os.path.join(MAPS, d))) \
            if os.path.isdir(MAPS) else []
        raise RuntimeError(f'stored map not found: {missing}. Save one first: '
                           f'ros2 run rover_navigation save_map <name>.  Saved maps: {have}')
    return db, yaml_file


def _global_on_nav_map(p):
    """Global costmap plans on /nav_map (map_combiner: arena walls + camera map, one size)."""
    g = p['global_costmap']['global_costmap']['ros__parameters']
    g['static_layer']['map_topic'] = '/nav_map'
    g['static_layer']['map_subscribe_transient_local'] = True


def add_stored_layer(nav_params):
    """Nav2 params for a STORED map: global costmap = /nav_map (walls + stored map, combined),
    local costmap = walls + stored map as a 2nd static layer (rolling window: no resizing)."""
    p = copy.deepcopy(nav_params)
    _global_on_nav_map(p)
    c = p['local_costmap']['local_costmap']['ros__parameters']
    plugins = list(c['plugins'])
    i = plugins.index('static_layer') + 1 if 'static_layer' in plugins else 0
    plugins.insert(i, 'stored_map_layer')
    c['plugins'] = plugins
    c['stored_map_layer'] = {
        'plugin': 'nav2_costmap_2d::StaticLayer',
        'map_topic': '/stored_map',
        'map_subscribe_transient_local': True,
        'track_unknown_space': False,      # not-yet-seen = free (the camera checks it live)
        'use_maps': True,
    }
    return p


def add_live_layer(nav_params):
    """Nav2 params where the GLOBAL costmap plans on /nav_map = arena walls + the map RTAB-Map is
    building right now: obstacles the camera saw during this run stay remembered for planning
    (the voxel layer alone forgets them after 40 s)."""
    p = copy.deepcopy(nav_params)
    _global_on_nav_map(p)
    return p


def combiner_node(camera_map_topic, use_sim_time):
    """map_combiner: /map (arena walls) + camera map -> /nav_map for Nav2's global costmap."""
    return Node(package='rover_navigation', executable='map_combiner', output='screen',
                parameters=[{'inputs': ['/map', camera_map_topic], 'output': '/nav_map',
                             'use_sim_time': use_sim_time}])


def map_server_nodes(yaml_file, use_sim_time):
    """A 2nd map_server publishing the stored camera map on /stored_map (+ its lifecycle manager)."""
    return [
        Node(package='nav2_map_server', executable='map_server', name='stored_map_server',
             output='screen',
             parameters=[{'yaml_filename': yaml_file, 'topic_name': 'stored_map',
                          'frame_id': 'map', 'use_sim_time': use_sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_stored_map', output='screen',
             parameters=[{'autostart': True, 'node_names': ['stored_map_server'],
                          'use_sim_time': use_sim_time, 'bond_timeout': 0.0}]),
    ]
