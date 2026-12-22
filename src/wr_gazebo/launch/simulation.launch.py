"""统一启动轮轨人物跟随仿真基础环境。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_file = os.path.join(
        get_package_share_directory('wr_gazebo'), 'launch',
        'person_follow_workflow.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
    ])
