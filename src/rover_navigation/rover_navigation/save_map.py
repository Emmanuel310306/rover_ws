"""
save_map: store the camera map (RTAB-Map) permanently, as files you can keep and open later.

    ros2 run rover_navigation save_map                 # name = map_<date>_<time>
    ros2 run rover_navigation save_map arena_run1      # your own name
    ros2 run rover_navigation save_map arena_run1 --db ~/rover_maps/runs/run_20261222_101500.db

Every real_nav run is stored automatically in ~/rover_maps/runs/run_<date>_<time>.db (the newest
one is ~/rover_maps/runs/latest.db = the default here). save_map gives it a name and exports it.
STOP THE LAUNCH FIRST (Ctrl+C): RTAB-Map writes the last part of the map when it closes.

Creates ~/rover_maps/<name>/ with:
    <name>.db          the full RTAB-Map map (images + 3-D + places); NAVIGATE on it:
                           ros2 launch rover_navigation real_nav.launch.py stored_map:=<name>
    <name>_cloud.ply   coloured 3-D point cloud (open with: rtabmap-databaseViewer, MeshLab, CloudCompare)
    <name>.pgm/.yaml   2-D map seen from above (white = free floor, black = obstacle)

Look at a saved map:   rtabmap-databaseViewer ~/rover_maps/<name>/<name>.db
"""
import argparse
import datetime
import os
import shutil
import subprocess
import sys


def running(name):
    return subprocess.run(['pgrep', '-x', name], capture_output=True).returncode == 0


def main():
    ap = argparse.ArgumentParser(description='Save the camera map (RTAB-Map) to ~/rover_maps/<name>/')
    ap.add_argument('name', nargs='?',
                    default=datetime.datetime.now().strftime('map_%Y%m%d_%H%M'))
    ap.add_argument('--db', default=None,
                    help='RTAB-Map database to save (default: the newest run)')
    ap.add_argument('--no-cloud', action='store_true', help='skip the 3-D .ply (faster, smaller)')
    a, _ = ap.parse_known_args()

    latest = os.path.expanduser('~/rover_maps/runs/latest.db')
    if a.db is None:
        a.db = latest if os.path.exists(latest) else '~/.ros/rover_vslam.db'
    src = os.path.realpath(os.path.expanduser(a.db))
    if not os.path.isfile(src):
        sys.exit(f'No map database at {src}  (drive the rover with real_nav.launch.py first)')
    print(f'map: {src}')
    if running('rtabmap') and src == os.path.realpath(latest):
        sys.exit('RTAB-Map is still running. Stop the launch first (Ctrl+C in its terminal, wait '
                 'for "Saving database... done"), then run save_map again.')

    out = os.path.expanduser(os.path.join('~/rover_maps', a.name))
    os.makedirs(out, exist_ok=True)
    db = os.path.join(out, a.name + '.db')
    print(f'1/2  copying the map database ({os.path.getsize(src) / 1e6:.0f} MB) -> {db}')
    shutil.copy2(src, db)

    what = ['--map'] + ([] if a.no_cloud else ['--cloud'])
    print('2/2  exporting the 2-D map' + ('' if a.no_cloud else ' + coloured 3-D cloud') + ' ...')
    r = subprocess.run(['rtabmap-export'] + what + ['--opt', '2', '--output_dir', out,
                                                    '--output', a.name, db],
                       capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout[-2000:], r.stderr[-2000:])
        sys.exit('export failed (the .db copy is saved anyway)')

    print('\nSAVED  ' + out)
    for f in sorted(os.listdir(out)):
        print(f'   {f:32s} {os.path.getsize(os.path.join(out, f)) / 1e6:8.1f} MB')
    print(f'\nLook at it:   rtabmap-databaseViewer {db}')
    print(f'Navigate on it (click "Nav2 Goal" in RViz):\n'
          f'   ros2 launch rover_navigation real_nav.launch.py stored_map:={a.name}')


if __name__ == '__main__':
    main()
