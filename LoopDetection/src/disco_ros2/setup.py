from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'disco_ros2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MR_SLAM Team',
    maintainer_email='user@example.com',
    description='ROS 2 port of DiSCO loop detection for multi-robot SLAM',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'disco_node = disco_ros2.disco_node:main',
        ],
    },
)
