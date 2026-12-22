#!/usr/bin/env python3
"""提供仿真轨道接触标志与几何诊断。

完整演示启用use_collision_sensor，使用Gazebo碰撞传感器确认承轨圆柱或
CAD轮盘与同侧轨道实际接触，发布/sim/rail_support；电机转矩由PID实际
施力和joint_states单独提供。本节点在该模式下不生成夹轨转矩。
未启用碰撞传感器时保留旧几何代理供既有场景兼容，它不等于物理转矩验证。
接触短时去抖在person_follow_workflow.launch.py调用处或本节点参数中调整。
"""

import math
import csv
import os
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ContactsState, LinkStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, String, UInt8


MODULES = (
    ('front_left', 0.30, -0.0275),
    ('front_right', -0.30, 0.0275),
    ('rear_right', -0.30, -0.0870),
    ('rear_left', 0.30, -0.0275),
)


def rotate_vector(quaternion, vector):
    """用单位四元数将轮组局部偏移旋转到世界坐标。"""
    x, y, z = vector
    qx, qy, qz, qw = (
        quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


def rail_height(x_position):
    """轨道入口从地面斜坡过渡到 50 mm 高的直轨中心。"""
    if x_position < -1.45 or x_position > 4.25:
        return None
    if x_position <= -0.75:
        ratio = (x_position + 1.45) / 0.70
        return 0.025 + 0.025 * max(0.0, min(1.0, ratio))
    return 0.050


def is_rail_contact(state,index,track,require_track,part='rail_flange_collision'):
    side='left' if index in (0,3) else 'right'
    prefix=track+'_' if require_track else ''
    models={prefix+side+'_rail',prefix+side+'_entry_ramp'}
    for robot,rail in ((state.collision1_name,state.collision2_name),
                       (state.collision2_name,state.collision1_name)):
        # 可含世界名前缀。以所属 model、link 和碰撞体核对，禁止相邻行或承重辊通过。
        other=rail.split('::')
        if len(other)<3 or other[-3] not in models:
            continue
        if not require_track:
            return True
        parts=robot.split('::')
        if (track and len(parts)>=3 and parts[-3]=='wheel_rail_chassis'
                and parts[-2]==MODULES[index][0]+'_wheel_link'
                and part in parts[-1]):
            return True
    return False


class SimulatedRailContact(Node):
    """计算每个承轨圆柱是否真正压到对应轨道。"""

    def __init__(self):
        super().__init__('simulated_rail_contact')
        self.declare_parameter('model_name', 'wheel_rail_chassis')
        self.declare_parameter('roller_radius', 0.040)
        self.declare_parameter('rail_radius', 0.025)
        self.declare_parameter('contact_tolerance', 0.004)
        self.declare_parameter('release_hysteresis', 0.008)
        self.declare_parameter('contact_effort', 1.20)
        self.use_collision_sensor = bool(self.declare_parameter(
            'use_collision_sensor', False).value)
        self.require_track = self.declare_parameter('require_track', False).value
        self.track = self.declare_parameter('fixed_track', '').value
        self.create_subscription(String, '/mission/track', self.select_track, 10)
        self.collision_contacts = [False] * 4
        self.collision_received_at = [None] * 4
        self.last_positive_collision_at = [None] * 4
        # 实际接触求解器会在相邻步之间切换接触点，仅滤除60 ms以内的短暂断点。
        self.collision_release_delay = float(self.declare_parameter(
            'collision_release_delay', 0.06).value)
        self.support_publisher = self.create_publisher(
            Float64MultiArray, '/sim/rail_support', 10)
        self.solver=self.declare_parameter('solver_contacts',False).value
        self.roller_at=[None]*4
        self.tire_at=[None]*4
        self.surface_pub=self.create_publisher(UInt8,'/sim/rail_surfaces',1)
        self.seen_pairs=set()
        if self.solver:
            path=Path(os.environ.get('ROS_LOG_DIR','/tmp'))/'solver_contacts.csv'
            self.trace=path.open('w',newline='',buffering=1)
            self.writer=csv.writer(self.trace)
            self.trace_limit=self.declare_parameter('trace_limit_mib',64).value*1024*1024
            self.trace_rows=0
            self.writer.writerow(['sim_s','wheel','robot','other','accepted','x','y','z','nx','ny','nz','depth'])
        for index, (name, _rail_y, _local_z) in enumerate(MODULES):
            self.create_subscription(
                ContactsState, ('/sim/solver_contacts/' if self.solver else '/sim/rail_contacts/') + name,
                lambda message, index=index: self.on_collision(index, message),
                qos_profile_sensor_data)
        self.model_name = str(self.get_parameter('model_name').value)
        self.contact_distance = (
            float(self.get_parameter('roller_radius').value)
            + float(self.get_parameter('rail_radius').value)
            + float(self.get_parameter('contact_tolerance').value))
        self.contact_effort = float(
            self.get_parameter('contact_effort').value)
        self.release_hysteresis = float(
            self.get_parameter('release_hysteresis').value)
        self.publisher = self.create_publisher(
            Float64MultiArray, '/sim/rail_contact_effort', 10)
        self.distance_publisher = self.create_publisher(
            Float64MultiArray, '/sim/rail_contact_distance', 10)
        self.last_contacts = [False] * 4
        if self.use_collision_sensor:
            # 不用车体真值触发碰撞发布，接触传感器失联超过窗口即清零。
            self.create_timer(.01, self.publish_collision)
        else:
            self.create_subscription(
                LinkStates, '/gazebo/link_states', self.on_link_states, 20)

    def select_track(self, message):
        if self.track != message.data:
            self.track = message.data
            self.last_positive_collision_at = [None] * 4
            self.roller_at=[None]*4
            self.tire_at=[None]*4

    def on_collision(self, index, message):
        # 来自Gazebo碰撞求解器的实际接触；仅允许对应侧的轨道或入口斜轨。
        now=self.get_clock().now()
        stamp=message.header.stamp
        ns=stamp.sec*1000000000+stamp.nanosec
        if self.solver:
            # 使用物理步时间。排队的过期消息不能用到达时间刷新接触。
            if not -30000000<=now.nanoseconds-ns<=100000000:
                return
            now=rclpy.time.Time(nanoseconds=ns,clock_type=now.clock_type)
        accepted=False
        for state in message.states:
            matched=is_rail_contact(state,index,self.track,self.require_track)
            accepted |= matched
            if self.solver and self.require_track:
                if is_rail_contact(state,index,self.track,True,'rail_roller_collision'):
                    if state.contact_normals and abs(state.contact_normals[0].z)>.70:
                        self.roller_at[index]=now
                if is_rail_contact(state,index,self.track,True,'tire_collision'):
                    self.tire_at[index]=now
            if self.solver:
                key=(state.collision1_name,state.collision2_name,matched)
                if key not in self.seen_pairs:
                    self.seen_pairs.add(key)
                    self.get_logger().info(f'solver pair {key[0]} <-> {key[1]} accepted={matched}')
                if (state.contact_positions and not self.trace.closed
                        and state.contact_normals and state.depths):
                    p,n=state.contact_positions[0],state.contact_normals[0]
                    self.writer.writerow([ns/1e9,MODULES[index][0],key[0],key[1],int(matched),
                                          p.x,p.y,p.z,n.x,n.y,n.z,state.depths[0]])
                    self.trace_rows+=1
                    if self.trace_rows%256==0 and self.trace.tell()>=self.trace_limit:
                        self.trace.close()
                        self.get_logger().info('Contact log limit reached. Contact detection remains active.')
        self.collision_contacts[index]=accepted
        self.collision_received_at[index]=now
        if accepted:
            self.last_positive_collision_at[index]=now

    def on_link_states(self, message):
        index_by_name = {name: index for index, name in enumerate(message.name)}
        efforts = [0.0] * 4
        distances = [float('nan')] * 4
        contacts = [False] * 4
        for module_index, (name, rail_y, local_z) in enumerate(MODULES):
            link_name = f'{self.model_name}::{name}_wheel_link'
            link_index = index_by_name.get(link_name)
            if link_index is None:
                continue
            pose = message.pose[link_index]
            offset = rotate_vector(pose.orientation, (0.0, 0.0, local_z))
            roller_x = pose.position.x + offset[0]
            roller_y = pose.position.y + offset[1]
            roller_z = pose.position.z + offset[2]
            center_z = rail_height(roller_x)
            if center_z is None:
                continue
            distance = math.hypot(roller_y - rail_y, roller_z - center_z)
            distances[module_index] = distance
            # Gazebo 的碰撞位置存在毫米级数值抖动。接触建立后使用稍大的
            # 释放阈值，避免真实压轨状态在阈值附近反复开关、清零3秒计时。
            release_margin = (
                self.release_hysteresis if self.last_contacts[module_index] else 0.0)
            contacts[module_index] = (
                distance <= self.contact_distance + release_margin)
            if contacts[module_index]:
                efforts[module_index] = self.contact_effort

        self.publish_contacts(contacts, efforts, distances)

    def publish_collision(self):
        now = self.get_clock().now()
        contacts = [
            stamp is not None and positive is not None and
            -.015 <= (now - stamp).nanoseconds / 1e9 <= 0.1 and
            -.015 <= (now - positive).nanoseconds / 1e9 <= self.collision_release_delay
            for stamp, positive in zip(
                self.collision_received_at, self.last_positive_collision_at)]
        if self.solver and self.require_track:
            # 低四位为承轨辊顶部支承，高四位为轮胎误碰圆管。两者均不能触发夹紧确认。
            mask=0
            for bit,stamp in enumerate(self.roller_at+self.tire_at):
                if stamp is not None and -.015<=(now-stamp).nanoseconds/1e9<=.12:
                    mask |= 1<<bit
            self.surface_pub.publish(UInt8(data=mask))
        self.publish_contacts(contacts, [0.0]*4, [float('nan')]*4)

    def publish_contacts(self, contacts, efforts, distances):
        support = Float64MultiArray()
        support.data = [1.0 if contact else 0.0 for contact in contacts]
        self.support_publisher.publish(support)

        if contacts != self.last_contacts:
            marks = ''.join('●' if value else '○' for value in contacts)
            kind = '实际碰撞接触' if self.use_collision_sensor else '几何代理接触'
            self.get_logger().info(f'{kind} FL/FR/RR/RL={marks}')
            self.last_contacts = contacts
        message_out = Float64MultiArray()
        message_out.data = efforts
        self.publisher.publish(message_out)
        distance_message = Float64MultiArray()
        distance_message.data = distances
        self.distance_publisher.publish(distance_message)


def main():
    rclpy.init()
    node = SimulatedRailContact()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.solver:
            node.trace.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
