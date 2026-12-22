"""启动物理轨道夹轨仿真，并将关节命令权交给轨道控制器。

可选启动参数：
  gui:=true           打开 Gazebo 图形界面（默认 false，无界面运行）
  uncontactable:=3    故障演示：指定模块永不报告接触（FL=0 FR=1 RR=2 RL=3），
                      多个模块用逗号分隔，例如 uncontactable:=1,3
  auto_verify:=true   随场景启动夹轨可见性与失败退出验收
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))

from rail_simulation import add_simulated_rail_constraint, generate_rail_launch

MODULE_COUNT = 4


def parse_uncontactable(text):
    """把 '1,3' 解析为 [1, 3]；空值或非法值回落到 [-1]（无故障）。"""
    values = []
    for item in str(text or '').replace(',', ' ').split():
        try:
            index = int(item)
        except ValueError:
            continue
        if 0 <= index < MODULE_COUNT:
            values.append(index)
    return sorted(set(values)) or [-1]


def truthy(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context):
    parameters = os.path.join(
        get_package_share_directory('wr_rail_controller'),
        'config', 'rail_controller_sim.yaml')
    uncontactable = parse_uncontactable(
        LaunchConfiguration('uncontactable').perform(context))
    expect_failure = uncontactable != [-1]
    actions = [Node(
        package='wr_rail_controller',
        executable='rail_controller_node',
        parameters=[parameters, {
            'use_sim_time': True,
            'simulated_uncontactable_modules': uncontactable,
        }],
        remappings=[
            ('cmd_vel', '/cmd_vel_chassis'),
            ('joint_states', '/joint_states'),
            ('steering_position_controller/commands', '/gazebo_raw/steering_commands'),
            ('wheel_velocity_controller/commands', '/gazebo_raw/wheel_commands'),
        ],
        output='screen',
    )]
    if truthy(LaunchConfiguration('auto_verify').perform(context)):
        # 验收脚本必须在夹轨开始前订阅话题，否则观察不到探测瞬态。
        actions.append(TimerAction(period=2.0, actions=[Node(
            package='wr_gazebo',
            executable='verify_staged_clamp_visibility.py',
            parameters=[{
                'use_sim_time': True,
                'expect_failure': expect_failure,
                'require_transient_observation': True,
            }],
            output='screen',
        )]))
    return actions


def generate_launch_description():
    description = generate_rail_launch(
        'physical_double_rail.world', spawn_x=0.0,
        module_y_offset=0.046)
    # generate_rail_launch 最后会加入自由路面舍轮控制器。
    # 夹轨测试需替换它，以保证只有一个节点拥有关节命令话题。
    description.entities.pop()
    add_simulated_rail_constraint(description)
    return LaunchDescription([
        DeclareLaunchArgument('uncontactable', default_value=''),
        DeclareLaunchArgument('auto_verify', default_value='false'),
        description,
        OpaqueFunction(function=launch_setup),
    ])
