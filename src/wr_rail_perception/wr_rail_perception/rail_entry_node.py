#!/usr/bin/env python3
"""轨道入口感知 ROS 2 节点。

节点将点云转换到 base_link，调用轨道几何检测，并发布入口位姿、
对准误差和可通行性。雷达外参在 wr_description 中维护，
检测阈值在 config/rail_perception.yaml 中调整。
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA, Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from wr_interfaces.msg import RailEntryEstimate

from .rail_geometry import combine_results, MotionWindow, EntranceConfirmation, RailGeometryConfig, detect_rail_geometry


class RailEntryPerceptionNode(Node):
    """封装坐标变换、点云转换和轨道入口结果发布。"""
    def __init__(self):
        super().__init__('rail_entry_perception')
        self.confirm = EntranceConfirmation()
        self.window = MotionWindow()
        self.fuse_sparse = self.declare_parameter('fuse_sparse', False).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        defaults = RailGeometryConfig()
        for name in defaults.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_points', 80000)
        self.declare_parameter('publish_debug', True)
        values = {}
        for name, field in defaults.__dataclass_fields__.items():
            value = self.get_parameter(name).value
            values[name] = int(value) if field.type is int else float(value)
        self.config = RailGeometryConfig(**values)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(RailEntryEstimate, 'rail_entry_estimate', 10)
        self.candidate_publisher = self.create_publisher(
            PointCloud2, 'rail_debug/candidate_points', 10)
        self.obstacle_publisher = self.create_publisher(
            PointCloud2, 'rail_debug/obstacle_points', 10)
        self.marker_publisher = self.create_publisher(
            MarkerArray, 'rail_debug/markers', 10)
        self.create_subscription(PointCloud2, 'lidar/points', self.on_cloud, qos_profile_sensor_data)

    @staticmethod
    def quaternion_matrix(rotation):
        x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
        norm = x * x + y * y + z * z + w * w
        if not math.isfinite(norm) or abs(norm-1.) > .01:
            raise ValueError('invalid TF quaternion')
        scale = 2.0 / norm
        return np.array([
            [1.0 - scale * (y * y + z * z), scale * (x * y - z * w),
             scale * (x * z + y * w)],
            [scale * (x * y + z * w), 1.0 - scale * (x * x + z * z),
             scale * (y * z - x * w)],
            [scale * (x * z - y * w), scale * (y * z + x * w),
             1.0 - scale * (x * x + y * y)],
        ])

    def transform_points(self, message):
        fields = {field.name for field in message.fields}
        if not {'x', 'y', 'z'}.issubset(fields):
            raise ValueError('PointCloud2 does not contain x/y/z fields')
        structured = point_cloud2.read_points(
            message, field_names=['x', 'y', 'z'], skip_nans=True)
        points = np.column_stack((structured['x'], structured['y'], structured['z']))
        if points.shape[0] > self.max_points:
            stride = int(math.ceil(points.shape[0] / self.max_points))
            points = points[::stride]
        if message.header.frame_id == self.base_frame:
            return points
        transform = self.tf_buffer.lookup_transform(
            self.base_frame, message.header.frame_id,
            Time.from_msg(message.header.stamp), timeout=Duration(seconds=0.05))
        rotation = self.quaternion_matrix(transform.transform.rotation)
        translation = transform.transform.translation
        offset = np.array([translation.x, translation.y, translation.z])
        if not np.isfinite(offset).all():
            raise ValueError('invalid TF translation')
        return points @ rotation.T + offset

    def publish_status(self, header, status, reason):
        output = RailEntryEstimate()
        output.header = header
        output.header.frame_id = self.base_frame
        output.traversability = status
        output.reason = reason
        self.publisher.publish(output)

    @staticmethod
    def color(red, green, blue, alpha=1.0):
        return ColorRGBA(r=float(red), g=float(green), b=float(blue), a=float(alpha))

    @staticmethod
    def line_marker(header, marker_id, namespace, points, color, width=0.025):
        marker = Marker()
        marker.header = header
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = width
        marker.color = color
        for x, y, z in points:
            point = Point()
            point.x, point.y, point.z = float(x), float(y), float(z)
            marker.points.append(point)
        return marker

    def publish_debug_result(self, header, result):
        if not self.publish_debug:
            return
        debug_header = Header(stamp=header.stamp, frame_id=self.base_frame)
        self.candidate_publisher.publish(point_cloud2.create_cloud_xyz32(
            debug_header, result.candidate_points.tolist()))
        self.obstacle_publisher.publish(point_cloud2.create_cloud_xyz32(
            debug_header, result.obstacle_points.tolist()))

        markers = MarkerArray()
        clear = Marker()
        clear.header = debug_header
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if result.detected:
            direction = np.array([math.cos(result.heading), math.sin(result.heading)])
            normal = np.array([-direction[1], direction[0]])
            start = np.array([result.entry_x, result.entry_y])
            end = start + result.visible_length * direction
            z = result.ground_z + 0.05
            for marker_id, offset, color in (
                    (1, 0.5 * result.spacing, self.color(0.1, 0.5, 1.0)),
                    (2, -0.5 * result.spacing, self.color(1.0, 0.3, 0.1))):
                rail_start = start + offset * normal
                rail_end = end + offset * normal
                markers.markers.append(self.line_marker(
                    debug_header, marker_id, 'fitted_rails',
                    [(rail_start[0], rail_start[1], z),
                     (rail_end[0], rail_end[1], z)], color))
            markers.markers.append(self.line_marker(
                debug_header, 3, 'rail_centreline',
                [(start[0], start[1], z + 0.02), (end[0], end[1], z + 0.02)],
                self.color(0.1, 1.0, 0.2), 0.035))

            entrance = Marker()
            entrance.header = debug_header
            entrance.ns = 'rail_entry_pose'
            entrance.id = 4
            entrance.type = Marker.ARROW
            entrance.action = Marker.ADD
            entrance.pose.position.x = result.entry_x
            entrance.pose.position.y = result.entry_y
            entrance.pose.position.z = z + 0.06
            entrance.pose.orientation.z = math.sin(0.5 * result.heading)
            entrance.pose.orientation.w = math.cos(0.5 * result.heading)
            entrance.scale.x = 0.35
            entrance.scale.y = 0.06
            entrance.scale.z = 0.06
            entrance.color = self.color(1.0, 1.0, 0.1)
            markers.markers.append(entrance)

            text = Marker()
            text.header = debug_header
            text.ns = 'rail_errors'
            text.id = 5
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = result.entry_x
            text.pose.position.y = result.entry_y
            text.pose.position.z = z + 0.35
            text.scale.z = 0.13
            text.color = self.color(1.0, 1.0, 1.0)
            text.text = (
                f'lateral={result.lateral_error:+.3f} m  '
                f'heading={math.degrees(result.heading):+.1f} deg  '
                f'confidence={result.confidence:.2f}')
            markers.markers.append(text)
        self.marker_publisher.publish(markers)

    def on_cloud(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds - stamp <= 250000000:
            self.confirm.reset()
            self.window.frames.clear()
            self.publish_status(message.header, RailEntryEstimate.SENSOR_FAULT, 'stale cloud')
            return
        try:
            points = self.transform_points(message)
        except (TransformException, ValueError, AssertionError) as error:
            self.confirm.reset()
            self.window.frames.clear()
            self.publish_status(
                message.header, RailEntryEstimate.SENSOR_FAULT, str(error))
            return
        result = detect_rail_geometry(points, self.config)
        if self.fuse_sparse:
            try:
                pose = self.tf_buffer.lookup_transform(
                    self.odom_frame, self.base_frame, Time.from_msg(message.header.stamp)).transform
                t = pose.translation
                merged = self.window.push(stamp, points, self.quaternion_matrix(pose.rotation),
                                          np.array([t.x, t.y, t.z]))
                if merged is not None:
                    result = combine_results(result, detect_rail_geometry(merged, self.config))
            except (TransformException, ValueError):
                self.window.frames.clear()
        if self.get_clock().now().nanoseconds - stamp > 250000000:
            self.confirm.reset()
            self.window.frames.clear()
            self.publish_status(message.header, RailEntryEstimate.SENSOR_FAULT, 'late processing')
            return
        self.publish_debug_result(message.header, result)
        confirmed = self.confirm.accept(result, stamp)
        if result.detected and not result.blocked and not confirmed:
            self.publish_status(message.header, RailEntryEstimate.UNKNOWN, 'confirming rail pair')
            return
        if not result.detected:
            status = (RailEntryEstimate.UNKNOWN if result.reason == 'ambiguous parallel rail pairs'
                      else RailEntryEstimate.NO_RAIL)
            self.publish_status(message.header, status, result.reason)
            return
        output = RailEntryEstimate()
        output.header = message.header
        output.header.frame_id = self.base_frame
        output.entry_pose.pose.position.x = result.entry_x
        output.entry_pose.pose.position.y = result.entry_y
        output.entry_pose.pose.orientation.z = math.sin(0.5 * result.heading)
        output.entry_pose.pose.orientation.w = math.cos(0.5 * result.heading)
        output.entry_pose.covariance[0] = 0.01
        output.entry_pose.covariance[7] = 0.01
        output.entry_pose.covariance[35] = math.radians(3.0) ** 2
        output.rail_direction.x = math.cos(result.heading)
        output.rail_direction.y = math.sin(result.heading)
        output.rail_spacing = result.spacing
        output.visible_length = result.visible_length
        output.lateral_error = result.lateral_error
        output.heading_error = result.heading
        output.confidence = result.confidence
        output.traversability = (
            RailEntryEstimate.BLOCKED if result.blocked else RailEntryEstimate.PASSABLE)
        output.reason = result.reason
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = RailEntryPerceptionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
