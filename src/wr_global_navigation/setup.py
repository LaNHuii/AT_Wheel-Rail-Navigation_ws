"""wr_global_navigation ROS 2 包的安装与资源声明。"""

from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'wr_global_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='AT Wheel-Rail Navigation Team',
    maintainer_email='maintainer@example.com',
    description='Prebuilt-map localization guard and fixed-home return support.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fixed_home_pose_node = wr_global_navigation.fixed_home_pose_node:main',
            'localization_guard_node = wr_global_navigation.localization_guard_node:main',
            'cmd_vel_adapter_node = wr_global_navigation.cmd_vel_adapter_node:main',
        ],
    },
)
