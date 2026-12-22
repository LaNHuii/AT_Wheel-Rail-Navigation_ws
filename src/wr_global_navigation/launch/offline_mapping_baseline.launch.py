"""启动MID-360S点云投影与slam_toolbox二维预建图基线。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def generate_launch_description():
    lidar_topic = LaunchConfiguration('lidar_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            _share('slam_toolbox', 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': params_file,
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('lidar_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'params_file',
            default_value=_share(
                'wr_global_navigation', 'config', 'slam_toolbox_mapping.yaml')),
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            parameters=[
                _share('wr_global_navigation', 'config', 'pointcloud_to_laserscan.yaml'),
                {'use_sim_time': use_sim_time}],
            remappings=[('cloud_in', lidar_topic), ('scan', 'scan')], output='screen'),
        slam,
    ])
