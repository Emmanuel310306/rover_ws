from glob import glob
from setuptools import setup

package_name = 'rover_hardware'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='emmanuel',
    description='Laptop <-> Arduino Mega bridge for the rover',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'rover_base = rover_hardware.rover_base_node:main',
        'twin_bridge = rover_hardware.twin_bridge:main',
        'odom_check = rover_hardware.odom_check:main',
    ]},
)
