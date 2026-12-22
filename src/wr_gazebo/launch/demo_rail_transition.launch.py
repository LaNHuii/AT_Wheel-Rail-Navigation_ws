"""启动分阶段进轨、夹轨与离轨仿真演示。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_file = os.path.join(
        get_package_share_directory('wr_gazebo'), 'launch',
        'staged_rail_entry.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('auto_run', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
        Node(package='wr_gazebo', executable='demo_dashboard.py', output='screen'),
        TimerAction(period=8.0, actions=[Node(
            package='wr_gazebo', executable='verify_staged_rail_entry.py',
            output='screen', condition=IfCondition(LaunchConfiguration('auto_run')),
        )]),
    ])
