from glob import glob
from setuptools import setup

package_name = 'rover_navigation'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rover',
    maintainer_email='rover@todo.todo',
    description='Stereo-depth camera VSLAM + Nav2 navigation between arena zones',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'go_to_zone = rover_navigation.go_to_zone:main',
        'vo_watchdog = rover_navigation.vo_watchdog:main',
        'make_arena_map = rover_navigation.make_arena_map:main',
        'mission = rover_navigation.mission:main',
        'actuator = rover_navigation.actuator_cli:main',
        'save_map = rover_navigation.save_map:main',
        'set_speed = rover_navigation.set_speed:main',
        'live_map_saver = rover_navigation.live_map_saver:main',
        'map_combiner = rover_navigation.map_combiner:main',
        'move = rover_navigation.move:main',
        'wheel_scale = rover_navigation.wheel_scale:main',
        'drive_camera = rover_navigation.drive_camera:main',
        'align_view = rover_navigation.align_view:main',
        'speed_window = rover_navigation.speed_window:main',
        'pit_detector = rover_navigation.pit_detector:main',
        'camera_calibrate = rover_navigation.camera_calibrate:run',
        'camera_mount = rover_navigation.camera_mount_node:main',
        'arena_align = rover_navigation.arena_align:main',
    ]},
)
