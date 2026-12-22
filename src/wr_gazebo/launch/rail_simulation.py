"""构建可复用的轮轨 Gazebo 启动描述，统一加载模型、场景和控制器。"""

import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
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


LEFT_STEERING_JOINTS = {'front_left_steering_joint', 'rear_left_steering_joint'}
RIGHT_STEERING_JOINTS = {'front_right_steering_joint', 'rear_right_steering_joint'}


def add_simulated_rail_constraint(description):
    """等效模拟进轨导向和四轮夹轨后的机械约束反力。"""
    # 调车时根据横向偏差、航向/横滚振荡调整 PD 参数；
    # 这些只是 Gazebo 简化机械约束，不会下发到实车。
    description.add_action(Node(
        package='wr_gazebo',
        executable='simulated_rail_constraint.py',
        parameters=[{
            'use_sim_time': True,
            'rail_center_y': 0.0,
            'rail_yaw': 0.0,
            'lateral_kp': 1800.0,
            'lateral_kd': 280.0,
            'yaw_kp': 2500.0,
            'yaw_kd': 300.0,
            'roll_kp': 500.0,
            'roll_kd': 120.0,
            'max_force': 300.0,
            'max_torque': 500.0,
            'max_roll_torque': 100.0,
        }],
        output='screen',
    ))


def build_rail_robot_description(model, module_y_offset=0.0, steering_pid=False, greenhouse=False):
    root = ET.fromstring(xacro.process_file(model).toxml())
    for joint in root.findall('joint'):
        name = joint.attrib.get('name', '')
        if name not in LEFT_STEERING_JOINTS | RIGHT_STEERING_JOINTS:
            continue
        origin = joint.find('origin')
        xyz = [float(value) for value in origin.attrib['xyz'].split()]
        xyz[1] += module_y_offset if name in LEFT_STEERING_JOINTS else -module_y_offset
        origin.attrib['xyz'] = ' '.join(f'{value:.9f}' for value in xyz)

    if steering_pid:
        # CAD中承轨辊根部还存在半径75 mm的轮盘；它的侧面会在转向时
        # 接近轨道。仅有40 mm承重圆柱会漏掉这类夹紧接触。
        # 轴向位置由Link_5/6/7/8.stl截面提取；这里只补充仿真碰撞体。
        flange_centers = {'front_left': -0.058, 'front_right': -0.003,
                          'rear_right': -0.0592, 'rear_left': -0.058}
        # 仿真舵向使用施力式位置PID，保留真实碰撞阻力与关节转矩反馈。
        # 参数单位分别为N·m/rad、N·m/(rad·s)、N·m·s/rad；仅作用于仿真。
        for joint in root.findall('ros2_control/joint'):
            if not joint.attrib['name'].endswith('_steering_joint'):
                continue
            joint.find('command_interface').set('name', 'position_pid')
            for name, value in (('pos_kp', '120.0'), ('pos_ki', '0.0'),
                                ('pos_kd', '6.0')):
                ET.SubElement(joint, 'param', name=name).text = value
            prefix = joint.attrib['name'].removesuffix('_steering_joint')
            link = root.find("link[@name='" + prefix + "_wheel_link']")
            flange = ET.SubElement(link, 'collision', name='rail_flange_collision')
            ET.SubElement(flange, 'origin',
                          xyz=f'0 0 {flange_centers[prefix]}', rpy='0 0 0')
            geometry = ET.SubElement(flange, 'geometry')
            ET.SubElement(geometry, 'cylinder', radius='0.075', length='0.006')
            # 仅监听承轨圆柱的碰撞体，地面与橡胶胎接触不能算作夹轨证据。
            wheel = ET.SubElement(root, 'gazebo', reference=prefix + '_wheel_link')
            sensor = ET.SubElement(wheel, 'sensor', name=prefix + '_rail_contact',
                                   type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '100'
            contact = ET.SubElement(sensor, 'contact')
            ET.SubElement(contact, 'collision').text = (
                prefix + '_wheel_link_fixed_joint_lump__rail_roller_collision_collision_1')
            ET.SubElement(contact, 'collision').text = (
                prefix + '_wheel_link_fixed_joint_lump__rail_flange_collision_collision_2')
            plugin = ET.SubElement(sensor, 'plugin',
                                   name=prefix + '_rail_bumper',
                                   filename='libgazebo_ros_bumper.so')
            ros = ET.SubElement(plugin, 'ros')
            ET.SubElement(ros, 'remapping').text = (
                'bumper_states:=/sim/rail_contacts/' + prefix)
            ET.SubElement(plugin, 'frame_name').text = 'world'
            if greenhouse:
                # 门控只取轮盘侧面所属碰撞体。承轨圆柱仅承重时不能宣布夹紧。
                contact.remove(contact.find('collision'))
    if greenhouse:
        robot_sensors(root)
    return ET.tostring(root, encoding='unicode')


def robot_sensors(root):
    # 固定安装在仿真车头，避免车身遮挡近场下视束。保留实车 xacro。
    root.find("joint[@name='mid360_joint']/origin").set("xyz","0.385 0 0.355")
    lidar = ET.fromstring("""<gazebo reference="mid360_link">
      <sensor name="greenhouse_lidar" type="ray">
        <always_on>true</always_on><update_rate>10</update_rate><visualize>false</visualize>
        <ray><scan><horizontal><samples>720</samples><resolution>1</resolution>
          <min_angle>-3.141593</min_angle><max_angle>3.141593</max_angle></horizontal>
          <vertical><samples>56</samples><resolution>1</resolution>
          <min_angle>-0.55</min_angle><max_angle>0.85</max_angle></vertical></scan>
          <range><min>0.12</min><max>20</max><resolution>0.004</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.002</stddev></noise>
        </ray>
        <plugin name="greenhouse_cloud" filename="libgazebo_ros_ray_sensor.so">
          <ros><remapping>~/out:=/livox/lidar</remapping></ros>
          <output_type>sensor_msgs/PointCloud2</output_type><frame_name>mid360_link</frame_name>
        </plugin>
      </sensor></gazebo>""")
    root.append(lidar)
    root.append(ET.fromstring("""<gazebo reference="imu_link">
      <sensor name="greenhouse_imu" type="imu">
        <always_on>true</always_on><update_rate>100</update_rate>
        <plugin name="greenhouse_imu_ros" filename="libgazebo_ros_imu_sensor.so">
          <ros><remapping>~/out:=/imu/data_raw</remapping></ros>
          <frame_name>imu_link</frame_name>
        </plugin>
      </sensor></gazebo>"""))



def generate_rail_launch(
        world_name, spawn_x, spawn_y=0.0, spawn_z=0.05,
        module_y_offset=0.0, steering_pid=False, greenhouse=False):
    gazebo_share = get_package_share_directory('gazebo_ros')
    simulation_share = get_package_share_directory('wr_gazebo')
    description_share = get_package_share_directory('wr_description')
    gateway_share = get_package_share_directory('wr_chassis_gateway')
    model = os.path.join(simulation_share, 'urdf', 'wr_chassis_gazebo.urdf.xacro')
    world = os.path.join(simulation_share, 'worlds', world_name)
    controllers = os.path.join(simulation_share, 'config', 'gazebo_controllers.yaml')
    gateway_parameters = os.path.join(gateway_share, 'config', 'chassis_gateway.yaml')
    gui = LaunchConfiguration('gui')
    robot_description = build_rail_robot_description(
        model, module_y_offset=module_y_offset, steering_pid=steering_pid, greenhouse=greenhouse)
    gazebo_model_path = os.pathsep.join(filter(None, [
        os.path.dirname(description_share),
        os.environ.get('GAZEBO_MODEL_PATH', ''),
        '/usr/share/gazebo-11/models',
    ]))

    # 只给 Gazebo 进程使用干净的临时 HOME，避免扫描用户
    # ~/.gazebo/models 中的大量压缩包导致 GUI 长时间无响应。
    gazebo = GroupAction(actions=[
        SetEnvironmentVariable('HOME', '/tmp/wr_gazebo_demo_home'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        *([SetEnvironmentVariable('GAZEBO_PLUGIN_PATH',os.pathsep.join(filter(None,[
            os.path.join(get_package_prefix('wr_gazebo'),'lib'),
            os.environ.get('GAZEBO_PLUGIN_PATH','')])))] if greenhouse else []),
        # Gazebo 会将 URDF 的 package://wr_description 转为
        # model://wr_description，因此搜索路径必须指向包目录的上一级。
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzserver.launch.py')),
            launch_arguments={
                'world': world,
                **({'params_file':os.path.join(simulation_share,'config','greenhouse_clock.yaml')}
                   if greenhouse else {}),
                'verbose': 'false',
                'pause': 'false',
            }.items(),
        ),
        # Humble 自带的 libgazebo_ros_eol_gui.so 在部分显卡环境会导致
        # gzclient 相机指针断言。该插件只显示 EOL 提示，不参与仿真。
        ExecuteProcess(
            cmd=['gzclient'],
            output='screen',
            additional_env={'GAZEBO_MODEL_PATH': gazebo_model_path},
            condition=IfCondition(gui),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        gazebo,
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            arguments=['-entity', 'wheel_rail_chassis', '-topic', 'robot_description',
                       '-x', str(spawn_x), '-y', str(spawn_y), '-z', str(spawn_z)],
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
            parameters=[gateway_parameters, {'use_sim_time': True}], output='screen',
            remappings=[('cmd_vel', '/mission/velocity')] if greenhouse else [],
        ),
        Node(
            package='wr_gazebo', executable='gazebo_command_adapter.py',
            parameters=[{
                'drive_signs': [-1.0, 1.0, -1.0, -1.0],
                'steering_signs': [1.0, 1.0, 1.0, 1.0],
                'steering_offsets': [0.0, 0.0, 0.0, 0.0],
            }], output='screen',
        ),
        *([] if greenhouse else [Node(
            package='wr_swerve_controller', executable='swerve_controller_node',
            parameters=[controllers],
            remappings=[
                ('cmd_vel', '/cmd_vel_chassis'),
                ('joint_states', '/joint_states'),
                ('swerve_state', '/swerve_state'),
                ('steering_position_controller/commands', '/gazebo_raw/steering_commands'),
                ('wheel_velocity_controller/commands', '/gazebo_raw/wheel_commands'),
            ], output='screen',
        )]),
    ])
