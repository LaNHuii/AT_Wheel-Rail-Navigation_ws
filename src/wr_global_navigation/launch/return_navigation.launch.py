"""启动预建地图定位、局部代价地图和固定起点返航导航。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_file = LaunchConfiguration('map')
    lidar_topic = LaunchConfiguration('lidar_topic')
    use_amcl = LaunchConfiguration('use_amcl')
    global_pose_topic = LaunchConfiguration('global_pose_topic')
    params_file = LaunchConfiguration('params_file')

    autostart = LaunchConfiguration('nav2_autostart')
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            _share('nav2_bringup', 'launch', 'localization_launch.py')),
        condition=IfCondition(use_amcl),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': 'False',
            'params_file': params_file,
        }.items())

    external_map_server = GroupAction(
        condition=UnlessCondition(use_amcl),
        actions=[
            Node(
                package='nav2_map_server', executable='map_server', name='map_server',
                parameters=[{'yaml_filename': map_file, 'use_sim_time': use_sim_time}],
                output='screen'),
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_map',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': ['map_server'],
                }], output='screen'),
        ])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            _share('nav2_bringup', 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': 'False',
            'params_file': params_file,
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('nav2_autostart', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('map', description='预建水泥通道二维地图yaml的绝对路径。'),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'use_amcl', default_value='true',
            description='true使用2D AMCL基线；false由外部3D LIO提供map到odom和global_pose。'),
        DeclareLaunchArgument(
            'global_pose_topic', default_value='/amcl_pose',
            description='全局定位后端输出的PoseWithCovarianceStamped话题。'),
        DeclareLaunchArgument(
            'params_file',
            default_value=_share('wr_global_navigation', 'config', 'nav2_return.yaml')),
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            parameters=[
                _share('wr_global_navigation', 'config', 'pointcloud_to_laserscan.yaml'),
                {'use_sim_time': use_sim_time}],
            remappings=[('cloud_in', lidar_topic), ('scan', 'scan')], output='screen'),
        localization,
        external_map_server,
        navigation,
        # 显式适配Nav2最终输出，避免内多层launch重映射顺序改变接口。
        Node(
            package='wr_global_navigation', executable='cmd_vel_adapter_node',
            parameters=[{'use_sim_time': use_sim_time}], output='screen'),
        Node(
            package='wr_global_navigation', executable='fixed_home_pose_node',
            parameters=[
                _share('wr_global_navigation', 'config', 'home_pose.yaml'),
                {'loaded_map': map_file},
                {'use_sim_time': use_sim_time}], output='screen'),
        Node(
            package='wr_global_navigation', executable='localization_guard_node',
            parameters=[
                _share('wr_global_navigation', 'config', 'localization_guard.yaml'),
                {'use_sim_time': use_sim_time}],
            remappings=[('global_pose', global_pose_topic)], output='screen'),
    ])
