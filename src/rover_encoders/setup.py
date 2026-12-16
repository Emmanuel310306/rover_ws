from glob import glob
from setuptools import setup

package_name = 'rover_encoders'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='emmanuel',
    description='Wheel encoder simulation and monitoring',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'encoder_sim = rover_encoders.encoder_sim:main',
            'encoder_monitor = rover_encoders.encoder_monitor:main',
            'encoder_check = rover_encoders.encoder_check:main',
        ],
    },
)
