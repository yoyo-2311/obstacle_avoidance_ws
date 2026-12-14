import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'obstacle_avoidance_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Youssef Sameh',
    maintainer_email='yoyosameh11@gmail.com',
    description='LiDAR-based reactive obstacle avoidance node.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stamp_velocity = obstacle_avoidance_controller.stamp_velocity:main',
            'obstacle_avoidance_node = obstacle_avoidance_controller.obstacle_avoidance_node:main',
        ],
    },
)
