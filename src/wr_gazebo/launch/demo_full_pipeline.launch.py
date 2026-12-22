"""启动人物跟随、进轨、轨内运行、离轨和遥控接管的完整演示。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    workflow = os.path.join(
        get_package_share_directory('wr_gazebo'), 'launch',
        'person_follow_workflow.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('auto_run', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(workflow),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
        Node(package='wr_gazebo', executable='demo_dashboard.py', output='screen'),
        TimerAction(period=8.0, actions=[Node(
            package='wr_gazebo', executable='verify_person_follow_workflow.py',
            output='screen', condition=IfCondition(LaunchConfiguration('auto_run')),
            # 验收节点退出后保留 Gazebo，便于人工检查最终车体、
            # 夹轨和离轨位姿。由操作员 Ctrl-C 结束整套演示。
        )]),
    ])
