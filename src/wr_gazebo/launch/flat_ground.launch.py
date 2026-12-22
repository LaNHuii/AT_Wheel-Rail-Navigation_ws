"""启动平地 Gazebo 场景，用于舍轮基本运动回归测试。"""

import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory('gazebo_ros')
    simulation_share = get_package_share_directory('wr_gazebo')
    description_share = get_package_share_directory('wr_description')
    gateway_share = get_package_share_directory('wr_chassis_gateway')
    model = os.path.join(simulation_share, 'urdf', 'wr_chassis_gazebo.urdf.xacro')
    world = os.path.join(simulation_share, 'worlds', 'flat_concrete.world')
    controllers = os.path.join(simulation_share, 'config', 'gazebo_controllers.yaml')
    gateway_parameters = os.path.join(gateway_share, 'config', 'chassis_gateway.yaml')
    gui = LaunchConfiguration('gui')
    gazebo_model_path = os.pathsep.join(filter(None, [
        os.path.dirname(description_share),
        os.environ.get('GAZEBO_MODEL_PATH', ''),
        '/usr/share/gazebo-11/models',
    ]))

    expanded_xml = xacro.process_file(model).toxml()
    robot_description = re.sub(r'<!--.*?-->', '', expanded_xml, flags=re.DOTALL)

    # 隔离用户 Gazebo 模型缓存，避免 GUI 扫描大量 tar.gz 时假死。
    gazebo = GroupAction(actions=[
        SetEnvironmentVariable('HOME', '/tmp/wr_gazebo_demo_home'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={
                'world': world,
                'verbose': 'false',
                'pause': 'false',
            }.items(),
        ),
        # 不加载仅用于寿命周期提示的 EOL GUI 插件，避免其触发
        # Gazebo Classic 相机指针断言；场景渲染和 ROS 仿真功能不受影响。
        ExecuteProcess(
            cmd=['gzclient'],
            output='screen',
            additional_env={'GAZEBO_MODEL_PATH': gazebo_model_path},
            condition=IfCondition(gui),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='Start the Gazebo graphical client.'
        ),
        gazebo,
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            arguments=[
                '-entity', 'wheel_rail_chassis', '-topic', 'robot_description',
                '-x', '0.0', '-y', '0.0', '-z', '0.03',
            ],
            output='screen',
        ),
        Node(
            package='controller_manager', executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='controller_manager', executable='spawner',
            arguments=['steering_position_controller', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='controller_manager', executable='spawner',
            arguments=['wheel_velocity_controller', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='wr_chassis_gateway', executable='cmd_vel_guard_node',
            parameters=[gateway_parameters, {'use_sim_time': True}],
            remappings=[
                ('cmd_vel', '/cmd_vel'),
                ('cmd_vel_chassis', '/cmd_vel_chassis'),
            ],
            output='screen',
        ),
        Node(
            package='wr_gazebo', executable='gazebo_command_adapter.py',
            parameters=[{
                'drive_signs': [-1.0, 1.0, -1.0, -1.0],
                'steering_signs': [1.0, 1.0, 1.0, 1.0],
                'steering_offsets': [0.0, 0.0, 0.0, 0.0],
            }],
            output='screen',
        ),
        Node(
            package='wr_swerve_controller', executable='swerve_controller_node',
            parameters=[controllers],
            remappings=[
                ('cmd_vel', '/cmd_vel_chassis'),
                ('joint_states', '/joint_states'),
                ('swerve_state', '/swerve_state'),
                ('steering_position_controller/commands', '/gazebo_raw/steering_commands'),
                ('wheel_velocity_controller/commands', '/gazebo_raw/wheel_commands'),
            ],
            output='screen',
        ),
    ])
