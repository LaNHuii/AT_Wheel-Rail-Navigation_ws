#!/usr/bin/env python3
"""把预建地图和全局位姿质量转换为统一返航定位状态。"""

import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from wr_interfaces.msg import GlobalLocalizationStatus

from .localization_guard import (LocalizationGuardConfig, evaluate_localization,
                                 pose_age_seconds, usable_map, valid_pose,
                                 center_on_free_cell, PoseContinuity)


class LocalizationGuardNode(Node):
    def __init__(self):
        super().__init__('global_localization_guard')
        defaults = LocalizationGuardConfig()
        self.declare_parameter('map_frame', defaults.map_frame)
        self.declare_parameter('pose_timeout', defaults.pose_timeout)
        self.declare_parameter('max_position_stddev', defaults.max_position_stddev)
        self.declare_parameter('max_yaw_stddev', defaults.max_yaw_stddev)
        self.declare_parameter('backend', 'unconfigured')
        self.declare_parameter('publish_rate', 10.0)
        self.config = LocalizationGuardConfig(
            map_frame=str(self.get_parameter('map_frame').value),
            pose_timeout=float(self.get_parameter('pose_timeout').value),
            max_position_stddev=float(self.get_parameter('max_position_stddev').value),
            max_yaw_stddev=float(self.get_parameter('max_yaw_stddev').value),
        )
        self.backend = str(self.get_parameter('backend').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        if publish_rate <= 0.0 or min(
                self.config.pose_timeout, self.config.max_position_stddev,
                self.config.max_yaw_stddev) <= 0.0:
            raise ValueError('localization guard thresholds and rate must be positive')
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.create_subscription(
            PoseWithCovarianceStamped, 'global_pose', self.on_pose, 10)
        self.publisher = self.create_publisher(
            GlobalLocalizationStatus, 'global_localization_status', 10)
        self.continuity = PoseContinuity()
        self.grid = None
        self.map_loaded = False
        self.pose = None
        self.pose_received_at = float('-inf')
        self.create_timer(1.0 / publish_rate, self.on_timer)

    def on_map(self, message):
        self.map_loaded = usable_map(message, self.config.map_frame)
        self.grid = message if self.map_loaded else None
        self.pose = None

    def on_pose(self, message):
        self.pose = None
        stamp = message.header.stamp
        ns = stamp.sec*10**9 + stamp.nanosec
        age = pose_age_seconds(self.get_clock().now().nanoseconds, ns, 0.)
        candidate = evaluate_localization(self.map_loaded, message.header.frame_id, age,
                                          message.pose.covariance, self.config)
        if (candidate.localized and valid_pose(message.pose.pose)
                and center_on_free_cell(self.grid, message.pose.pose)
                and self.continuity.check(ns, message.pose.pose)):
            self.pose = message
        self.pose_received_at = time.monotonic()

    def on_timer(self):
        frame = self.pose.header.frame_id if self.pose is not None else ''
        covariance = self.pose.pose.covariance if self.pose is not None else []
        age = time.monotonic() - self.pose_received_at
        if self.pose is not None:
            stamp = self.pose.header.stamp
            age = pose_age_seconds(self.get_clock().now().nanoseconds,
                                   stamp.sec * 10**9 + stamp.nanosec, age)
        result = evaluate_localization(
            self.map_loaded, frame, age, covariance, self.config)
        output = GlobalLocalizationStatus()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.config.map_frame
        output.map_loaded = self.map_loaded
        output.localized = result.localized
        output.position_stddev = float(result.position_stddev)
        output.yaw_stddev = float(result.yaw_stddev)
        output.backend = self.backend
        output.reason = ('pose jump latched; check initialization and restart guard'
                         if self.continuity.fault else result.reason)
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationGuardNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
