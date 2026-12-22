"""启动人物跟随、进离轨、底盘仲裁与本地定位的集成仿真。

rear_advance_distance按仿真底盘轴距设置，exit_distance仍为短行程流程验证值。
实车必须使用wr_rail_controller/config/rail_controller.yaml中标定后的行程。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from rail_simulation import add_simulated_rail_constraint, generate_rail_launch


def generate_person_follow_workflow(world_name='rail_entry.world', spawn_x=-2.4):
    """构建人物跟随控制链。

    轨道入口集成测试使用 rail_entry.world；单独的自由路面
    跟随演示使用 flat_concrete.world，避免把“可横移的跟随”
    误解为“已经在轨道内运行”。
    """
    # 轨道场景使用 CAD 与 600 mm 轨距的横向匹配量；
    # 纯自由路面演示保留原始轮组位置。
    module_y_offset = 0.0 if world_name == 'flat_concrete.world' else 0.046
    description = generate_rail_launch(
        world_name, spawn_x=spawn_x, module_y_offset=module_y_offset,
        steering_pid=True)
    description.entities.pop()
    rail_config = os.path.join(
        get_package_share_directory('wr_rail_controller'),
        'config', 'rail_controller_sim.yaml')
    person_config = os.path.join(
        get_package_share_directory('wr_person_following'),
        'config', 'person_following.yaml')
    localization_launch = os.path.join(
        get_package_share_directory('wr_localization'),
        'launch', 'localization.launch.py')
    description.add_action(Node(
        package='wr_rail_controller',
        executable='rail_controller_node',
        parameters=[rail_config, {
            'initial_mode': 0,
            'auto_start_probe': False,
            # 碰撞传感器仅作轨道接触门控；夹轨转矩取施力式PID的实际关节反馈。
            'simulate_contact': True,
            'use_simulated_geometric_contact': True,
            'use_simulated_joint_effort': True,
            'straighten_after_simulated_contact': False,
            'contact_effort_threshold': 1.0,
            'hard_effort_limit': 35.0,
            # 四个舵向关节的轴均为+Z，左右必须反向旋转才形成内八。
            'clamp_directions': [-1.0, 1.0, 1.0, -1.0],
            'use_sim_time': True,
        }],
        remappings=[
            ('cmd_vel', '/cmd_vel_chassis'),
            ('steering_position_controller/commands', '/gazebo_raw/steering_commands'),
            ('wheel_velocity_controller/commands', '/gazebo_raw/wheel_commands'),
        ],
        output='screen',
    ))
    if world_name != 'flat_concrete.world':
        description.add_action(Node(
            package='wr_gazebo',
            executable='simulated_rail_contact.py',
            parameters=[{
                'use_sim_time': True,
                'use_collision_sensor': True,
                'collision_release_delay': 0.06,
                # 以下距离参数只用于几何诊断，实际夹轨判定不读取距离代理值。
                'contact_tolerance': 0.0051,
                'release_hysteresis': 0.008,
            }],
            output='screen',
        ))
        description.add_action(Node(
            package='wr_gazebo',
            executable='simulated_rail_perception.py',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ))
        add_simulated_rail_constraint(description)
    description.add_action(Node(
        package='wr_chassis_gateway',
        executable='cmd_vel_arbiter_node',
        parameters=[{'use_sim_time': True}],
        remappings=[('cmd_vel_selected', '/cmd_vel')],
        output='screen',
    ))
    description.add_action(Node(
        package='wr_gazebo',
        executable='sim_chassis_backend.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    ))
    description.add_action(Node(
        package='wr_person_following',
        executable='person_follow_node',
        parameters=[person_config, {'use_sim_time': True}],
        output='screen',
    ))
    description.add_action(Node(
        package='wr_rail_controller',
        executable='rail_transition_node',
        parameters=[{
            'use_sim_time': True,
            # 前承轨圆柱真正进入斜轨起点后再夹轨；若在轨道
            # 前 0.20 m 就停车探测，圆柱无论怎样旋转都不可能接触轨道。
            'front_probe_entry_x': -0.15,
            # 前轮确认后至少前进一个前后轴距，确保后轮真正到达轨道入口，
            # 再开始后轮夹轨探测；不能用较短展示距离代替真实几何行程。
            # 0.72 m为当前仿真模型标定值，实车需按实际轴距重新标定。
            'rear_advance_distance': 0.72,
            'exit_distance': 0.15,
            'rear_advance_speed': 0.12,
            'exit_speed': 0.08,
        }],
        output='screen',
    ))
    description.add_action(Node(
        package='wr_task_manager',
        executable='wr_task_manager_node',
        parameters=[{
            'use_sim_time': True,
            # GUI 演示包含可见夹轨停留和真实轴距推进，
            # 超时需要覆盖完整机械过程。
            'transition_timeout': 120.0,
        }],
        output='screen',
    ))
    description.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={'use_sim_time': 'true'}.items(),
    ))
    return description


def generate_launch_description():
    return generate_person_follow_workflow()
