"""Run the actual rail Action server against isolated synthetic feedback, no robot drivers."""
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from wr_interfaces.action import ExecuteRailTransition as Transition
from wr_interfaces.msg import (ChassisState,ChassisControlCommand,RailClampCommand,
    RailClampFeedback,LocalSafetyState,ReverseExitEvidence)
from wr_rail_controller.rail_transition_node import RailTransitionNode


def scenario(case):
    node=RailTransitionNode()
    node.reverse_enabled=case!='disabled'
    test=Node('feedback_test')
    executor=MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(test)
    client=ActionClient(test,Transition,'execute_rail_transition')
    ch=ChassisState(enabled=True,motor_power_ready=True,active_mode=ChassisState.MODE_ON_RAIL,
                    active_control_source=ChassisState.SOURCE_AUTONOMOUS)
    ev=ReverseExitEvidence(rear_observed=True,rear_clear=True,reference_valid=True,
                           distance_remaining=.11,surface_feedback_valid=True,rail_contact_mask=15)
    ev.header.frame_id='base_link'
    safety=LocalSafetyState(data_fresh=True)
    feedback=RailClampFeedback()
    pubs=[(test.create_publisher(type(m),topic,10),m) for topic,m in
          [('chassis_state',ch),('reverse_exit_evidence',ev),('local_safety_state',safety),
           ('rail_clamp_feedback',feedback)]]
    speeds=[]
    test.create_subscription(ChassisControlCommand,'chassis_control_command',
        lambda m:setattr(ch,'active_mode',m.requested_mode),10)
    test.create_subscription(RailClampCommand,'rail_clamp_request',
        lambda m:setattr(feedback,'sequence_id',m.sequence_id),10)
    test.create_subscription(Twist,'cmd_vel_transition',lambda m:speeds.append(m.linear.x),10)
    def tick():
        now=time.monotonic()
        speed=speeds[-1] if speeds else 0.
        ch.measured_twist.linear.x=speed
        ev.distance_remaining+=speed*(now-tick.last)
        tick.last=now
        if ev.distance_remaining<.04:
            ev.rail_contact_mask=0
            ev.road_confirmed=True
        if speed<0 and case=='rear_blocked':
            ev.rear_clear=False
        for pub,msg in pubs:
            msg.header.stamp=test.get_clock().now().to_msg()
            if msg is ev and case=='absent':
                continue
            pub.publish(msg)
        executor.spin_once(timeout_sec=.005)
        time.sleep(.002)
    tick.last=time.monotonic()
    def wait(seconds,until):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline and not until():
            tick()
    try:
        assert client.wait_for_server(timeout_sec=2)
        wait(.25,lambda:False)
        f=client.send_goal_async(Transition.Goal(operation=Transition.Goal.EXIT_REVERSE,timeout=6.))
        wait(2,f.done)
        assert f.done()
        handle=f.result()
        if case in ('absent','disabled'):
            assert not handle.accepted and not speeds
        else:
            assert handle.accepted
            r=handle.get_result_async()
            if case=='cancel':
                wait(2,lambda:any(v<0 for v in speeds))
                handle.cancel_goal_async()
            wait(7,r.done)
            assert r.done()
            result=r.result().result
            wait(.15,lambda:False)
            assert result.success==(case=='normal'),result.message
            assert (ch.active_mode==ChassisState.MODE_FREE_SURFACE)==(case=='normal')
            assert speeds[-1]==0 and -.050001<=min(speeds)<0 and max(speeds)==0
            if case=='cancel':
                assert result.result_code==result.RESULT_CANCELLED
        print('CHECK',case,'PASS',len(speeds),'commands',flush=True)
    finally:
        executor.shutdown()
        client.destroy()
        node.action_server.destroy()
        node.destroy_node()
        test.destroy_node()


if __name__=='__main__':
    rclpy.init(args=['--ros-args','-r',f'__ns:=/wr_reverse_test_{os.getpid()}'])
    try:
        for case in ['disabled','absent','normal','rear_blocked','cancel']:
            scenario(case)
    finally:
        rclpy.shutdown()
