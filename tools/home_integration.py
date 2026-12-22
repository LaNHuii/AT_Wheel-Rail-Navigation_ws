"""In-process test of home configuration, mission events, and localization watchdog."""
import os
import time
import sys
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from wr_interfaces.msg import GlobalLocalizationStatus
from wr_global_navigation.fixed_home_pose_node import FixedHomePoseNode
from wr_global_navigation.localization_guard_node import LocalizationGuardNode


def main(case):
    args=['--ros-args','-r',f'__ns:=/wr_home_test_{os.getpid()}',
          '-p','approved_map:=/test/map.yaml',
          '-p','loaded_map:='+('/wrong.yaml' if case=='wrong_map' else '/test/map.yaml'),
          '-p','publish_rate:=10.0']
    if case!='uncalibrated':
        args+=['-p','calibrated:=true']
    rclpy.init(args=args)
    home=FixedHomePoseNode()
    guard=LocalizationGuardNode()
    probe=Node('test_input')
    executor=SingleThreadedExecutor()
    for n in [home,guard,probe]:
        executor.add_node(n)
    targets,requests,states=[],[],[]
    probe.create_subscription(PoseStamped,'home_pose',targets.append,10)
    probe.create_subscription(Bool,'return_home_request',requests.append,10)
    probe.create_subscription(GlobalLocalizationStatus,'global_localization_status',states.append,10)
    complete=probe.create_publisher(Bool,'mission_complete',10)
    low=probe.create_publisher(Bool,'battery_low',10)
    qos=rclpy.qos.QoSProfile(depth=1,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    grid_pub=probe.create_publisher(OccupancyGrid,'map',qos)
    pose_pub=probe.create_publisher(PoseWithCovarianceStamped,'global_pose',10)

    def step(t):
        end=time.monotonic()+t
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.01)

    try:
        step(.3)
        for source in [complete,low]:
            for value in (True,True,False):
                source.publish(Bool(data=value))
                step(.05)
        if case=='calibrated':
            assert targets and len(requests)==2 and all(m.data for m in requests)
        else:
            assert not targets and not requests
        print('CHECK',case,'PASS requests',len(requests),flush=True)
        if case!='calibrated':
            return
        g=OccupancyGrid()
        g.header.frame_id='map'
        g.info.width=100
        g.info.height=20
        g.info.resolution=.1
        g.info.origin.orientation.w=1.
        g.data=[0]*2000
        grid_pub.publish(g)
        step(.12)
        m=PoseWithCovarianceStamped()
        m.header.frame_id='map'
        m.pose.pose.orientation.w=1.
        m.pose.pose.position.y=.5
        m.pose.covariance[0]=m.pose.covariance[7]=.01
        m.pose.covariance[35]=.005
        for x,expected in [(1.,True),(1.02,True),(5.,False),(5.01,False)]:
            m.header.stamp=probe.get_clock().now().to_msg()
            m.pose.pose.position.x=x
            pose_pub.publish(m)
            step(.2)
            assert states and states[-1].localized==expected,states[-1]
        assert 'latched' in states[-1].reason
        print('CHECK localization_jump PASS',flush=True)
    finally:
        executor.shutdown()
        for n in [home,guard,probe]:
            n.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main(sys.argv[1])
