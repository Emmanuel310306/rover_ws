"""
Helpers for the planning map (used by real_nav.launch.py and sim_nav.launch.py).

LIVE (default, also with mission:=true): Nav2 plans on the camera map being built right now. With
    known_only (default) the blue path is ONLY on floor the camera has already seen: a goal on
    unseen floor -> the path ends at the edge of the seen floor nearest the goal and grows as the
    rover drives and the camera sees more (add_live_layer + combiner_node(known_only=True)).

STORED:

    1. MAP:      drive around (keyboard or RViz goals) with the normal launch, Ctrl+C, then
                     ros2 run rover_navigation save_map my_map
    2. NAVIGATE: ros2 launch rover_navigation real_nav.launch.py stored_map:=my_map
                 -> RTAB-Map LOCALIZATION mode on my_map.db (finds the rover in the stored map,
                    does not change it), Nav2 plans on my_map.yaml (what the camera saw) PLUS the
                    arena walls map (transparent walls the camera cannot see), click "Nav2 Goal".
                 KNOWN FLOOR ONLY (known_only:=true, default): paths (blue line) only on floor
                 the camera has seen; not-mapped floor counts as an obstacle. Straight lines
                 (rover_planner); rocks / bricks / pits seen live are avoided with straight lines.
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


def check_calibration(db):
    """Warn if the stored map was recorded BEFORE the camera mount was calibrated."""
    from rover_navigation.camera_mount import MOUNT_FILE as mount
    if not os.path.isfile(mount):
        print('[stored_map] NOTE: camera mount never calibrated (ros2 run rover_navigation '
              'camera_calibrate). A tilted camera marks the floor as obstacles.', flush=True)
    elif os.path.getmtime(db) < os.path.getmtime(mount):
        print('\n[stored_map] WARNING: this map was recorded BEFORE the camera calibration\n'
              '[stored_map]   (its floor may be marked as obstacles). Record a new map: launch\n'
              '[stored_map]   real_nav WITHOUT stored_map, drive around, Ctrl+C, then stored_map:=last\n',
              flush=True)


def add_stored_layer(nav_params, known_only=True):
    """Nav2 params for a STORED map: global costmap = /nav_map (walls + stored map, combined),
    local costmap = walls + stored map as a 2nd static layer (rolling window: no resizing).
    known_only: the planner may only use floor the camera has seen."""
    p = copy.deepcopy(nav_params)
    _global_on_nav_map(p)
    gb = p['planner_server']['ros__parameters']['GridBased']
    gb['allow_unknown'] = not known_only
    gb['partial_paths'] = False          # the stored map does not grow: unseen goal = error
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


def add_live_layer(nav_params, known_only=True):
    """Nav2 params where the GLOBAL costmap plans on /nav_map = arena walls + the map RTAB-Map is
    building right now: obstacles the camera saw during this run stay remembered for planning
    (the voxel layer alone forgets them after 40 s).
    known_only: paths ONLY on floor the camera has seen during this run. A goal on floor not seen
    yet -> the path ends at the edge of the seen floor nearest the goal, facing it (partial path);
    it grows every second as the camera sees more, until it reaches the goal."""
    p = copy.deepcopy(nav_params)
    _global_on_nav_map(p)
    gb = p['planner_server']['ros__parameters']['GridBased']
    gb['allow_unknown'] = not known_only
    gb['partial_paths'] = known_only
    gb['seen_map_topic'] = '/seen_map' if known_only else ''   # from map_combiner
    return p


def combiner_node(camera_map_topic, use_sim_time, known_only=False, stored_yaml=''):
    """map_combiner: /map (arena walls) + camera map -> /nav_map for Nav2's global costmap.
    stored_yaml: the stored camera map file; the combiner loads it and publishes /stored_map.
    known_only: only floor the camera has seen is drivable (the walls map adds only walls)."""
    return Node(package='rover_navigation', executable='map_combiner', output='screen',
                parameters=[{'inputs': ['/map'] + ([] if stored_yaml else [camera_map_topic]),
                             'output': '/nav_map',
                             'stored_yaml': stored_yaml,
                             'known_only': known_only,
                             'walls_only': ['/map'] if known_only else [''],
                             'use_sim_time': use_sim_time}])
