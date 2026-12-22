#!/usr/bin/python3
"""Gazebo R1 静置试验。仅请求夹轨与回正，不发送行驶速度。"""
import csv
import math
import os
from pathlib import Path
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float64MultiArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from wr_interfaces.msg import RailClampCommand as Cmd, RailClampFeedback as Fb


class Bench(Node):
    steps = ((Cmd.START_PROBE,3),(Cmd.RELEASE,3),(Cmd.START_PROBE,15),(Cmd.RELEASE,15))

    def __init__(self):
        super().__init__('greenhouse_bench')
        self.pub = self.create_publisher(Cmd,'rail_clamp_request',10)
        self.create_subscription(Fb,'rail_clamp_feedback',self.receive,10)
        self.create_subscription(JointState,'joint_states',self.joints,qos_profile_sensor_data)
        self.create_timer(.05,self.tick)
        self.sample = None
        self.stable = None
        self.last_joint = -1.
        self.index = 0
        self.sent = None
        self.finished = False
        self.failed = False
        self.next_trial = False
        self.batch = self.declare_parameter('batch', False).value
        self.last_report = -5.
        self.support = [0.]*4
        self.pose = [float('nan')]*7
        self.create_subscription(Float64MultiArray,'/sim/rail_support',self.on_support,10)
        self.create_subscription(ModelStates,'/gazebo/model_states',self.on_pose,qos_profile_sensor_data)
        path=Path(os.environ.get('ROS_LOG_DIR','/tmp'))/'greenhouse_bench.csv'
        self.trace=path.open('w',newline='',buffering=1)
        self.writer=csv.writer(self.trace)
        columns=['angle_deg','speed_rad_s','torque_Nm','jump_Nm','support','hold_s','confirmed']
        self.writer.writerow(['sim_s','seq','mask','state','x','y','z','qx','qy','qz','qw']+
                             [wheel+'_'+c for c in columns for wheel in ('FL','FR','RR','RL')])
        self.get_logger().info(f'bench waiting for fresh joints and centered wheels, trace={path}')

    def on_support(self,msg):
        if len(msg.data)==4:
            self.support=list(msg.data)

    def on_pose(self,msg):
        # 真值只写审计记录，不参与判断、控制或姿态修正。
        if 'wheel_rail_chassis' in msg.name:
            pose=msg.pose[msg.name.index('wheel_rail_chassis')]
            p,q=pose.position,pose.orientation
            self.pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def joints(self,msg):
        ids = [i for i,name in enumerate(msg.name) if name.endswith('_steering_joint')]
        if len(ids)==4 and all(i<len(msg.effort) and math.isfinite(msg.effort[i]) for i in ids):
            self.last_joint = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def receive(self,msg):
        self.sample = msg
        if self.finished:
            return
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.sent is not None or t-self.last_report>=1.:
            self.writer.writerow([round(t,4),msg.sequence_id,msg.active_module_mask,msg.state]+
                [round(x,6) for x in self.pose]+[round(math.degrees(x),3) for x in msg.steering_angle]+
                [round(x,5) for group in (msg.steering_velocity,msg.steering_torque,msg.torque_jump,
                     self.support,msg.contact_hold_time,msg.contact_confirmed) for x in group])
        if t-self.last_report>=1.:
            self.last_report=t
            self.get_logger().info(f'bench t={t:.2f} seq={msg.sequence_id} state={msg.state} '
                f'mask={msg.active_module_mask} joints_age={t-self.last_joint:.3f} '
                f'deg={[round(math.degrees(x),2) for x in msg.steering_angle]} '
                f'Nm={[round(x,2) for x in msg.steering_torque]} support={self.support} '
                f'hold={[round(x,2) for x in msg.contact_hold_time]}')

    def send(self,action,mask):
        c=Cmd()
        c.header.stamp=self.get_clock().now().to_msg()
        c.action,c.module_mask,c.sequence_id=action,mask,101+self.index
        c.max_probe_angle=math.radians(45)
        c.probe_angular_speed=math.radians(10)
        c.timeout=12.
        self.pub.publish(c)
        self.sent=self.now()
        self.get_logger().info(f'bench sent seq={c.sequence_id} action={action} mask={mask}')

    def tick(self):
        if self.finished:
            return
        t,f=self.now(),self.sample
        # JointState 由物理时间标记，可能比最近一次 /clock 广播略早到达。
        fresh=(f is not None and -.11<=t-self.last_joint<.2 and
               -.01<=t-f.header.stamp.sec-f.header.stamp.nanosec*1e-9<.2)
        if self.sent is not None and (not fresh or t-self.sent>14.):
            self.index+=1
            self.send(Cmd.CANCEL,15)
            self.get_logger().error('bench stopped: stale feedback or deadline')
            self.finished=True
            return
        if not fresh or not self.pub.get_subscription_count():
            self.stable=None
            return
        action,mask=self.steps[self.index]
        if self.sent is None:
            if self.index==0:
                if f.state!=Fb.IDLE or not all(abs(a)<.01 for a in f.steering_angle):
                    self.stable=None
                    return
                if self.stable is None:
                    self.stable=t
                if t-self.stable<2.:
                    return
            self.send(action,mask)
            return
        if f.sequence_id!=101+self.index or f.active_module_mask!=mask:
            return
        if f.state in (Fb.TIMEOUT,Fb.OVERTORQUE,Fb.SENSOR_FAULT,Fb.CANCELLED):
            self.get_logger().error(f'bench failed seq={f.sequence_id}: {f.reason}')
            if action==Cmd.START_PROBE and f.state==Fb.TIMEOUT:
                self.failed=True  # 超时只回正，不继续下一次探测。
            else:
                self.finished=True
                return
        elif action==Cmd.START_PROBE:
            if f.state!=Fb.PROBE_CONFIRMED or not all(
                    f.contact_confirmed[i] and f.contact_hold_time[i]>=3.
                    for i in range(4) if mask & (1<<i)):
                return
        elif f.state!=Fb.IDLE or not all(abs(a)<=math.radians(.5) for a in f.steering_angle):
            return
        self.get_logger().info(f'bench seq={f.sequence_id} state={f.state} angle_rad={list(f.steering_angle)} hold_s={list(f.contact_hold_time)}')
        self.index+=1
        self.sent=None
        self.finished=self.index==len(self.steps) or (self.failed and action==Cmd.RELEASE)
        if self.finished:
            self.get_logger().info('bench ended after failure' if self.failed else 'static bench completed')
            # 只有超时后收到同序号 IDLE 且四轮均在零位，才可重建下一场景。
            self.next_trial = self.failed and self.batch and action==Cmd.RELEASE


def main():
    rclpy.init()
    node=Bench()
    try:
        while rclpy.ok() and not node.next_trial:
            rclpy.spin_once(node,timeout_sec=.2)
        if node.next_trial:
            node.get_logger().info('BATCH_TIMEOUT_RELEASED')
    except KeyboardInterrupt:
        pass
    finally:
        node.trace.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
