"""检查施力式舵向、CAD轮盘碰撞体和实际接触传感器是否完整配置。"""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    'wr_rail_simulation_model', PACKAGE / 'launch' / 'rail_simulation.py')
simulation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(simulation)


def model(steering_pid):
    return ET.fromstring(simulation.build_rail_robot_description(
        str(PACKAGE / 'urdf' / 'wr_chassis_gazebo.urdf.xacro'),
        module_y_offset=0.046, steering_pid=steering_pid))


def test_measured_clamp_uses_force_based_pid_and_live_effort():
    root = model(True)
    joints = root.findall('ros2_control/joint')
    steering = [j for j in joints if j.attrib['name'].endswith('_steering_joint')]
    assert len(steering) == 4
    for joint in steering:
        assert joint.find('command_interface').attrib['name'] == 'position_pid'
        assert float(joint.find("param[@name='pos_kp']").text) > 0.0
        assert joint.find("state_interface[@name='effort']") is not None


def test_each_roller_has_cad_flange_and_collision_sensor():
    root = model(True)
    for prefix in ('front_left', 'front_right', 'rear_right', 'rear_left'):
        link = root.find("link[@name='" + prefix + "_wheel_link']")
        flange = link.find("collision[@name='rail_flange_collision']/geometry/cylinder")
        assert float(flange.attrib['radius']) == 0.075
        assert float(flange.attrib['length']) == 0.006
        sensor = root.find("gazebo/sensor[@name='" + prefix + "_rail_contact']")
        collisions = [entry.text for entry in sensor.findall('contact/collision')]
        assert len(collisions) == 2
        assert all('tire' not in name for name in collisions)
        assert sensor.find('plugin').attrib['filename'] == 'libgazebo_ros_bumper.so'


def test_legacy_scenarios_keep_their_existing_position_interface():
    root = model(False)
    assert root.find('.//command_interface').attrib['name'] == 'position'
    assert root.find(".//collision[@name='rail_flange_collision']") is None
