#!/usr/bin/env python3
"""用 Gazebo 可见人物的真实相对位姿生成跟随观测。

该节点仍是“视觉接口替身”，但 nearest_body_distance 不再是
脚本预设值，而是根据底盘与 demo_person 的 Gazebo 位姿实时计算。
"""

import math

from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
import rclpy
from rclpy.node import Node
from wr_interfaces.msg import LocalSafetyState, RailEntryEstimate, TrackedPerson


class DemoFollowTarget(Node):
    """驱动可见人物路径，并从 Gazebo 位姿生成人员观测。"""

    def __init__(self):
        super().__init__('demo_follow_target')
        self.declare_parameter('vehicle_front_offset', 0.46)
        self.declare_parameter('vehicle_half_width', 0.44)
        self.declare_parameter('person_body_radius', 0.16)
        self.declare_parameter('person_model_name', 'demo_person')
        self.vehicle_front_offset = float(
            self.get_parameter('vehicle_front_offset').value)
        self.vehicle_half_width = float(
            self.get_parameter('vehicle_half_width').value)
        self.person_body_radius = float(
            self.get_parameter('person_body_radius').value)
        self.person_model_name = str(
            self.get_parameter('person_model_name').value)
        # use_sim_time 节点刚创建时 /clock 可能尚未到达，此时 now=0。
        # 在首个定时回调中记录起点，避免轨迹直接跳到第数秒。
        self.started_at = None
        self.robot_pose = None
        self.person_pose = None
        self.pending_set_state = None
        self.target_publisher = self.create_publisher(TrackedPerson, 'tracked_person', 10)
        self.safety_publisher = self.create_publisher(LocalSafetyState, 'local_safety_state', 10)
        self.estimate_publisher = self.create_publisher(RailEntryEstimate, 'rail_entry_estimate', 10)
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self.on_model_states, 10)
        self.set_state_client = self.create_client(
            SetEntityState, '/gazebo/set_entity_state')
        self.create_timer(0.05, self.publish_sample)

    def on_model_states(self, message):
        if 'wheel_rail_chassis' in message.name:
            index = message.name.index('wheel_rail_chassis')
            self.robot_pose = message.pose[index]
        if self.person_model_name in message.name:
            index = message.name.index(self.person_model_name)
            self.person_pose = message.pose[index]

    @staticmethod
    def person_trajectory(elapsed):
        """返回人物在世界坐标系中的可重复路径。"""
        start_x = 1.45
        speed = 0.12
        if elapsed < 5.0:
            return start_x + speed * elapsed, 0.0, True
        if elapsed < 10.0:
            ratio = (elapsed - 5.0) / 5.0
            return start_x + speed * elapsed, 0.25 * ratio, True
        if elapsed < 15.0:
            ratio = (elapsed - 10.0) / 5.0
            return start_x + speed * elapsed, 0.25 - 0.50 * ratio, True
        if elapsed < 21.0:
            return start_x + speed * 15.0, -0.25, False
        ratio = min((elapsed - 21.0) / 5.0, 1.0)
        return (
            start_x + speed * (15.0 + elapsed - 21.0),
            -0.25 * (1.0 - ratio),
            True,
        )

    def move_person(self, x, y):
        if not self.set_state_client.service_is_ready():
            return
        if self.pending_set_state is not None and not self.pending_set_state.done():
            return
        state = EntityState()
        state.name = self.person_model_name
        state.reference_frame = 'world'
        state.pose.position.x = float(x)
        state.pose.position.y = float(y)
        state.pose.position.z = 0.0
        state.pose.orientation.w = 1.0
        request = SetEntityState.Request()
        request.state = state
        self.pending_set_state = self.set_state_client.call_async(request)

    def relative_person_geometry(self):
        """计算车体前端到人体简化圆柱表面的水平距离。"""
        robot = self.robot_pose
        person = self.person_pose
        q = robot.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        dx = person.position.x - robot.position.x
        dy = person.position.y - robot.position.y
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        relative_x = cos_yaw * dx + sin_yaw * dy
        relative_y = -sin_yaw * dx + cos_yaw * dy
        front_dx = max(0.0, relative_x - self.vehicle_front_offset)
        # 距离基准是人体圆柱到车体整条前边缘的最近距离。
        # 当人物在车体侧前方时，这一算法也会考虑前角，
        # 避免只量到车头中心而高估真实间距。
        lateral_to_front_edge = max(
            0.0, abs(relative_y) - self.vehicle_half_width)
        nearest_surface = max(
            0.0,
            math.hypot(front_dx, lateral_to_front_edge) - self.person_body_radius,
        )
        longitudinal_surface = max(
            0.0,
            max(0.0, relative_x - self.vehicle_front_offset)
            - self.person_body_radius,
        )
        return relative_x, relative_y, nearest_surface, longitudinal_surface

    def publish_sample(self):
        now = self.get_clock().now()
        if self.started_at is None:
            self.started_at = now
        elapsed = (now - self.started_at).nanoseconds * 1.0e-9
        person_x, person_y, person_is_moving = self.person_trajectory(elapsed)
        self.move_person(person_x, person_y)

        stamp = self.get_clock().now().to_msg()
        if self.robot_pose is not None and self.person_pose is not None:
            relative_x, lateral, nearest_gap, longitudinal_gap = (
                self.relative_person_geometry())
            # 人物停下后允许底盘先收敛到 30 cm 附近；到位后
            # 发布 STATIONARY，验证停车逻辑。
            activity = TrackedPerson.MOVING
            if not person_is_moving and nearest_gap <= 0.35:
                activity = TrackedPerson.STATIONARY
            target = TrackedPerson()
            target.header.stamp = stamp
            target.header.frame_id = 'base_link'
            target.session_id = 1
            target.binding_id = 1
            target.tracker_id = 1
            target.tracking_state = TrackedPerson.TRACKED
            target.activity = activity
            target.position.x = float(relative_x)
            target.position.y = float(lateral)
            target.nearest_body_distance = float(nearest_gap)
            target.longitudinal_distance = float(longitudinal_gap)
            target.lateral_offset = float(lateral)
            target.detection_confidence = 1.0
            target.identity_confidence = 1.0
            target.depth_valid_fraction = 1.0
            target.original_target = True
            self.target_publisher.publish(target)

        safety = LocalSafetyState()
        safety.header.stamp = stamp
        safety.header.frame_id = 'base_link'
        safety.data_fresh = True
        safety.rotation_safe = True
        safety.nearest_obstacle_distance = 2.0
        self.safety_publisher.publish(safety)

        # 保持轨道入口未知，避免单独跟随演示误触发进轨。
        estimate = RailEntryEstimate()
        estimate.header.stamp = stamp
        estimate.header.frame_id = 'base_link'
        estimate.traversability = RailEntryEstimate.NO_RAIL
        estimate.confidence = 0.0
        self.estimate_publisher.publish(estimate)


def main(args=None):
    rclpy.init(args=args)
    node = DemoFollowTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
