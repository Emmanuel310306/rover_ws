"""Camera (ZED) mount on the rover: ~/rover_maps/camera_mount.yaml, written by camera_calibrate,
read by real_nav.launch.py. Values: zed_camera_link relative to base_footprint (m, rad)."""
import os

import yaml

MOUNT_FILE = os.path.expanduser('~/rover_maps/camera_mount.yaml')
# defaults = the ZED mount MEASURED from the floor in the real recording of 23-Dec 07:41 (13 depth
# images of open lab floor: 19.0-19.8 deg down, 0.61-0.63 m high, sideways ~0). Used only until
# the first good auto calibration writes MOUNT_FILE. (Before: 0 deg -> floor marked as obstacles.)
DEFAULTS = {'cam_x': 0.175, 'cam_y': 0.0, 'cam_z': 0.615, 'cam_pitch': 0.337, 'cam_roll': 0.0}


def load_mount():
    """(values, source): the calibration file if there is one, else the defaults."""
    m = dict(DEFAULTS)
    if os.path.isfile(MOUNT_FILE):
        with open(MOUNT_FILE) as f:
            m.update({k: float(v) for k, v in (yaml.safe_load(f) or {}).items() if k in DEFAULTS})
        return m, MOUNT_FILE
    return m, 'defaults (NOT calibrated: ros2 run rover_navigation camera_calibrate)'


def save_mount(values, by='camera_calibrate'):
    """Write the mount (cam_x, cam_y, cam_z, cam_pitch, cam_roll) to MOUNT_FILE."""
    import math
    import time
    os.makedirs(os.path.dirname(MOUNT_FILE), exist_ok=True)
    tmp = MOUNT_FILE + '.tmp'
    with open(tmp, 'w') as f:
        f.write(f"# ZED mount, measured by {by} on {time.strftime('%Y-%m-%d %H:%M')}\n"
                '# zed_camera_link relative to base_footprint (floor under the wheel centre).\n'
                '# real_nav.launch.py reads this; launch arguments (cam_pitch:=...) override it.\n'
                f"# pitch {math.degrees(values['cam_pitch']):.1f} deg down, "
                f"roll {math.degrees(values['cam_roll']):.1f} deg\n")
        yaml.safe_dump({k: round(float(values[k]), 4) for k in DEFAULTS}, f, sort_keys=False)
    os.replace(tmp, MOUNT_FILE)
