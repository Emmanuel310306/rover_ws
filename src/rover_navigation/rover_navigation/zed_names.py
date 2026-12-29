"""Topic names of the ZED 2 camera driver (zed_wrapper), for BOTH driver versions.

The ZED driver renamed its colour-picture topics in version 5.1:

    driver 5.1 and newer  (laptops with an RTX card, ZED SDK 5.6)
        /zed/zed_node/rgb/color/rect/image        /zed/zed_node/rgb/color/rect/camera_info
    driver 5.0            (laptops with a GTX 10xx card: ZED SDK 5.0 is the last one for them)
        /zed/zed_node/rgb/image_rect_color         /zed/zed_node/rgb/camera_info

Depth (depth/depth_registered), IMU (imu/data) and odometry (odom) have the same names in both.
Every launch file and node of rover_navigation takes the picture topics from here, so the same
code works on both laptops. install.sh picks the driver that fits the graphics card.

    python3 -m rover_navigation.zed_names      prints which driver is installed + the names
"""
import functools
import os
import re

ZED_NS = '/zed/zed_node/'


@functools.lru_cache(maxsize=None)
def driver_version():
    """(major, minor) of the installed zed_wrapper, or None when it is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        with open(os.path.join(get_package_share_directory('zed_wrapper'), 'package.xml')) as f:
            m = re.search(r'<version>\s*(\d+)\.(\d+)', f.read())
        return (int(m.group(1)), int(m.group(2))) if m else None
    except Exception:       # not installed (simulation-only laptop) / unreadable
        return None


def old_driver():
    """True for the ZED driver 5.0 (GTX 10xx laptops), which uses the old picture topic names."""
    v = driver_version()
    return v is not None and v < (5, 1)


def rgb_image(ns=ZED_NS):
    """Rectified colour picture (left camera)."""
    return ns + ('rgb/image_rect_color' if old_driver() else 'rgb/color/rect/image')


def rgb_info(ns=ZED_NS):
    """Camera info (lens + picture size) that belongs to rgb_image()."""
    return ns + ('rgb/camera_info' if old_driver() else 'rgb/color/rect/camera_info')


NEW_IMAGE = ZED_NS + 'rgb/color/rect/image'
NEW_INFO = ZED_NS + 'rgb/color/rect/camera_info'


def rviz_config(path):
    """RViz file to open: the file itself, or (old driver) a copy in ~/.ros with the old topic names."""
    if not old_driver():
        return path
    with open(path) as f:
        text = f.read()
    if NEW_IMAGE not in text and NEW_INFO not in text:
        return path
    out = os.path.join(os.path.expanduser('~/.ros'), 'zed50_' + os.path.basename(path))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write(text.replace(NEW_IMAGE, rgb_image()).replace(NEW_INFO, rgb_info()))
    return out


def main():
    v = driver_version()
    print('ZED driver (zed_wrapper):', 'not installed' if v is None else '%d.%d' % v,
          '-> old picture topic names (driver 5.0)' if old_driver() else '')
    print('  picture    :', rgb_image())
    print('  camera info:', rgb_info())


if __name__ == '__main__':
    main()
