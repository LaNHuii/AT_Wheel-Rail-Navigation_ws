"""T 字温室。默认保留 46 mm 偏移，其余为独立几何对照，不写回 CAD。"""
import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
sys.path.insert(0,os.path.dirname(__file__))
from rail_simulation import generate_rail_launch


def include(pkg, filename, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share(pkg),'launch',filename)),
        launch_arguments={'use_sim_time':'true',**args}.items())


def controller_parameters(offset=.046):
    # Humble 合并同名 /** 段后，具名节点段仍可覆盖最后的通配设置。
    # 在 launch 内先合并成一个字典，让旧场景的自动探测不会抢先运行。
    path=os.path.join(share('wr_rail_controller'),'config','rail_controller_sim.yaml')
    with open(path,encoding='utf-8') as f:
        params=yaml.safe_load(f)['rail_controller']['ros__parameters']
    y=.335+offset
    params.update(module_y=[y,-y,-y,y],use_sim_time=True,initial_mode=0,auto_start_probe=False,
                  simulate_contact=True,centre_stopped_on_ground=True,
                  use_simulated_joint_effort=True,straighten_after_simulated_contact=False,
                  simulated_split_drive=True,simulated_probe_window=.30,simulated_feedback_filter_time=.25,
                  hard_effort_limit=35.,contact_effort_threshold=1.,contact_hold_duration=3.)
    return params


def setup(context):
    arg=lambda key: LaunchConfiguration(key).perform(context)
    bench=arg('bench')=='true'
    offset=float(arg('module_y_offset'))
    cfg=os.path.join(share('wr_gazebo'),'config')
    # 静置工况选 R1 中段，车头朝 +X。两种入口都不加载真值估计或位姿修正。
    desc=generate_rail_launch('greenhouse.world',
        spawn_x=3.2 if bench else 0.,spawn_y=2.2 if bench else 0.,
        spawn_z=.035, module_y_offset=offset,steering_pid=True,greenhouse=True)
    sim={'use_sim_time':True}
    def node(pkg,executable,params,remap=()):
        return Node(package=pkg,executable=executable,output='screen',
                    parameters=[{**params,**sim}],remappings=list(remap))
    actions=[desc,
        node('wr_rail_controller','rail_controller_node',controller_parameters(offset),
            [('cmd_vel','/cmd_vel_chassis'),
             ('steering_position_controller/commands','/gazebo_raw/steering_commands'),
             ('wheel_velocity_controller/commands','/gazebo_raw/wheel_commands')]),
        node('wr_gazebo','simulated_rail_contact.py',
            {'use_collision_sensor':True,'solver_contacts':True,'require_track':True,'collision_release_delay':.06,
             'fixed_track':'R1' if bench else ''}),
        node('wr_rail_perception','rail_entry_perception',
            {'roi_min_x':.65,'roi_max_x':3.85,'roi_half_width':.82,
             'pipe_radius':.025,'minimum_line_points':15,'line_distance_threshold':.027,
             'minimum_visible_length':.68,'maximum_heading':.32,'publish_debug':False},
             [('lidar/points','/livox/lidar')])]
    if bench:
        batch=context.launch_configurations.get('batch','false')=='true'
        actions.append(Node(package='wr_gazebo',executable='greenhouse_bench.py',
                            output='screen',parameters=[{**sim,'batch':batch}],
                            on_exit=[Shutdown(reason='bench run finished')] if batch else None))
    else:
        actions.extend([
            include('wr_localization','localization.launch.py'),
            include('wr_global_navigation','return_navigation.launch.py',
                nav2_autostart='false',map=os.path.join(cfg,'greenhouse_map.yaml'),
                params_file=os.path.join(cfg,'greenhouse_nav.yaml')),
            node('wr_gazebo','greenhouse_mission.py',
                {'plan':os.path.join(cfg,'greenhouse.yaml'),'half_track':.335+offset,
                 'simulate_person':arg('simulate_person')=='true'})])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('bench',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('batch',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('simulate_person',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('module_y_offset',default_value='0.046',choices=['0.046','0.028','0.027','0.026','0.025']),
        OpaqueFunction(function=setup)])
