"""启动可见人物模型与自由路面跟随演示。"""

import importlib.util
import os

from launch.actions import TimerAction
from launch_ros.actions import Node


def load_workflow_builder():
    """按文件路径加载 *.launch.py，避免 Python 模块名中的点号问题。"""
    launch_path = os.path.join(
        os.path.dirname(__file__), 'person_follow_workflow.launch.py')
    specification = importlib.util.spec_from_file_location(
        'wr_person_follow_workflow_launch', launch_path)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module.generate_person_follow_workflow


def generate_launch_description():
    generate_person_follow_workflow = load_workflow_builder()
    description = generate_person_follow_workflow(
        world_name='flat_concrete.world', spawn_x=0.0)
    # generate_rail_launch 已声明 gui 参数，这里只附加演示节点。
    description.add_action(Node(
        package='wr_gazebo', executable='demo_dashboard.py',
        parameters=[{'use_sim_time': True}], output='screen'))
    description.add_action(TimerAction(period=6.0, actions=[Node(
        package='wr_gazebo', executable='demo_follow_target.py',
        parameters=[{
            'use_sim_time': True,
            'vehicle_front_offset': 0.46,
            'vehicle_half_width': 0.44,
            'person_body_radius': 0.16,
        }],
        output='screen',
    )]))
    return description
