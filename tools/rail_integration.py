"""Private ROS node test using synthetic stamped XYZ clouds and odometry."""
import os
import time
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from wr_interfaces.msg import RailEntryEstimate as Estimate
from wr_rail_perception.rail_entry_node import RailEntryPerceptionNode


def main():
    rclpy.init(args=['--ros-args','-r',f'__ns:=/rail_check_{os.getpid()}','-p','fuse_sparse:=true'])
    node=RailEntryPerceptionNode()
    probe=rclpy.create_node('rail_probe')
    results=[]
    probe.create_subscription(Estimate,'rail_entry_estimate',results.append,10)
    rng=np.random.default_rng(50)
    floor=np.c_[rng.uniform(.2,3.8,1200),rng.uniform(-1.,1.,1200),np.full(1200,-.25)]

    def send(k,expected,blocked=False,old=False):
        x=np.linspace(.4,3.,60)[k%3::3]
        points=np.vstack([floor,*[np.c_[x,np.full_like(x,y),np.full_like(x,-.20)] for y in (-.3,.3)]])
        if blocked:
            points=np.vstack([points,np.tile([1.,.0,-.04],(10,1))])
        stamp=node.get_clock().now()
        if old:
            stamp-=rclpy.duration.Duration(seconds=1.)
        header=Header(frame_id='base_link',stamp=stamp.to_msg())
        if not old:
            pose=TransformStamped()
            pose.header=Header(frame_id='odom',stamp=header.stamp)
            pose.child_frame_id='base_link'
            pose.transform.rotation.w=1.
            node.tf_buffer.set_transform(pose,'test')
        n=len(results)
        node.on_cloud(create_cloud_xyz32(header,points.astype(np.float32)))
        until=time.monotonic()+1.
        while len(results)==n and time.monotonic()<until:
            rclpy.spin_once(probe,timeout_sec=.02)
        assert len(results)>n and results[-1].traversability==expected,[(m.traversability,m.reason) for m in results]

    try:
        time.sleep(.15)
        for k,expected in enumerate([Estimate.NO_RAIL]*2+[Estimate.UNKNOWN]*2+[Estimate.PASSABLE]):
            send(k,expected)
        send(5,Estimate.BLOCKED,blocked=True)
        send(6,Estimate.SENSOR_FAULT,old=True)
        print('CHECK rail_tf_sparse PASS', [m.traversability for m in results])
    finally:
        node.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
