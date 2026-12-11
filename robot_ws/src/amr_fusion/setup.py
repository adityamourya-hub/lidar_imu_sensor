import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_fusion'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Wheel + IMU + LiDAR EKF fusion with robot_localization, slip injection and rosbag2 scoring.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'wheel_slip_injector = amr_fusion.wheel_slip_injector:main',
            'covariance_relay = amr_fusion.covariance_relay:main',
            'drive_pattern = amr_fusion.drive_pattern:main',
            'evaluate_bag = amr_fusion.evaluate_bag:main',
        ],
    },
)
