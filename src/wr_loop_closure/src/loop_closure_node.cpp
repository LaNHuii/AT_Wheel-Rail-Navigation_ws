// FAST-LIO回环后端：Scan Context提出候选，GICP复核，Ceres优化SE(2)位姿图。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "wr_loop_closure/pose_graph.hpp"
#include "wr_loop_closure/scan_context.hpp"

namespace wr_loop_closure
{

namespace
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & quaternion)
{
  const double sin_yaw = 2.0 * (
    quaternion.w * quaternion.z + quaternion.x * quaternion.y);
  const double cos_yaw = 1.0 - 2.0 * (
    quaternion.y * quaternion.y + quaternion.z * quaternion.z);
  return std::atan2(sin_yaw, cos_yaw);
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(0.5 * yaw);
  quaternion.w = std::cos(0.5 * yaw);
  return quaternion;
}

double stampSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + 1.0e-9 * static_cast<double>(stamp.nanosec);
}

Eigen::Matrix4f poseMatrix(const Pose2d & pose)
{
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  const float cosine = static_cast<float>(std::cos(pose.yaw));
  const float sine = static_cast<float>(std::sin(pose.yaw));
  transform(0, 0) = cosine;
  transform(0, 1) = -sine;
  transform(1, 0) = sine;
  transform(1, 1) = cosine;
  transform(0, 3) = static_cast<float>(pose.x);
  transform(1, 3) = static_cast<float>(pose.y);
  return transform;
}

Pose2d poseFromMatrix(const Eigen::Matrix4f & transform)
{
  return {
    static_cast<double>(transform(0, 3)),
    static_cast<double>(transform(1, 3)),
    std::atan2(
      static_cast<double>(transform(1, 0)),
      static_cast<double>(transform(0, 0)))};
}

}  // namespace

struct Keyframe
{
  rclcpp::Time stamp;
  Pose2d raw_pose;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
  Eigen::MatrixXf descriptor;
};

struct LoopRecord
{
  int from;
  int to;
  double scan_context_distance;
  double gicp_fitness;
};

class LoopClosureNode : public rclcpp::Node
{
public:
  LoopClosureNode()
  : Node("fastlio_loop_closure"), scan_context_(loadScanContextConfig())
  {
    odometry_topic_ = declare_parameter<std::string>("odometry_topic", "/Odometry");
    cloud_topic_ = declare_parameter<std::string>(
      "body_cloud_topic", "/cloud_registered_body");
    map_frame_ = declare_parameter<std::string>("map_frame", "camera_init");
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 1.0);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.261799);
    keyframe_minimum_time_ = declare_parameter<double>("keyframe_minimum_time", 0.50);
    maximum_sync_error_ = declare_parameter<double>("maximum_sync_error", 0.12);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.20);
    minimum_range_ = declare_parameter<double>("minimum_range", 0.50);
    maximum_range_ = declare_parameter<double>("maximum_range", 40.0);
    gicp_maximum_correspondence_ = declare_parameter<double>(
      "gicp_maximum_correspondence", 1.5);
    gicp_maximum_iterations_ = declare_parameter<int>("gicp_maximum_iterations", 60);
    gicp_maximum_fitness_ = declare_parameter<double>("gicp_maximum_fitness", 0.30);
    maximum_translation_correction_ = declare_parameter<double>(
      "maximum_translation_correction", 5.0);
    maximum_yaw_correction_ = declare_parameter<double>(
      "maximum_yaw_correction", 0.785398);
    odometry_translation_weight_ = declare_parameter<double>(
      "odometry_translation_weight", 10.0);
    odometry_rotation_weight_ = declare_parameter<double>(
      "odometry_rotation_weight", 10.0);
    loop_translation_weight_ = declare_parameter<double>(
      "loop_translation_weight", 20.0);
    loop_rotation_weight_ = declare_parameter<double>("loop_rotation_weight", 20.0);
    optimized_map_voxel_size_ = declare_parameter<double>(
      "optimized_map_voxel_size", 0.12);
    optimized_map_path_ = declare_parameter<std::string>(
      "optimized_map_path", "/tmp/wr_fastlio_optimized_map.pcd");
    trajectory_csv_path_ = declare_parameter<std::string>(
      "trajectory_csv_path", "/tmp/wr_loop_closure_trajectory.csv");
    loop_csv_path_ = declare_parameter<std::string>(
      "loop_csv_path", "/tmp/wr_loop_closure_edges.csv");

    validateParameters();
    raw_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
      "loop_closure/raw_path", rclcpp::QoS(1).transient_local());
    optimized_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
      "loop_closure/optimized_path", rclcpp::QoS(1).transient_local());
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "loop_closure/markers", rclcpp::QoS(1).transient_local());
    map_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "loop_closure/optimized_map", rclcpp::QoS(1).transient_local());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "loop_closure/status", rclcpp::QoS(10));

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LoopClosureNode::onOdometry, this, std::placeholders::_1));
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LoopClosureNode::onCloud, this, std::placeholders::_1));
    save_service_ = create_service<std_srvs::srv::Trigger>(
      "loop_closure/save_optimized_map",
      std::bind(
        &LoopClosureNode::onSaveMap, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(), "Loop closure backend ready: odom=%s cloud=%s",
      odometry_topic_.c_str(), cloud_topic_.c_str());
  }

private:
  ScanContextConfig loadScanContextConfig()
  {
    ScanContextConfig config;
    config.rings = declare_parameter<int>("scan_context_rings", config.rings);
    config.sectors = declare_parameter<int>("scan_context_sectors", config.sectors);
    config.maximum_radius = declare_parameter<double>(
      "scan_context_maximum_radius", config.maximum_radius);
    config.height_offset = declare_parameter<double>(
      "scan_context_height_offset", config.height_offset);
    config.candidate_count = declare_parameter<int>(
      "scan_context_candidate_count", config.candidate_count);
    config.exclude_recent = declare_parameter<int>(
      "scan_context_exclude_recent", config.exclude_recent);
    config.maximum_distance = declare_parameter<double>(
      "scan_context_maximum_distance", config.maximum_distance);
    return config;
  }

  void validateParameters() const
  {
    if (keyframe_distance_ <= 0.0 || keyframe_angle_ <= 0.0 ||
      keyframe_minimum_time_ < 0.0 || maximum_sync_error_ <= 0.0 || voxel_size_ <= 0.0 ||
      minimum_range_ < 0.0 || maximum_range_ <= minimum_range_ ||
      gicp_maximum_correspondence_ <= 0.0 || gicp_maximum_iterations_ <= 0 ||
      gicp_maximum_fitness_ <= 0.0 || optimized_map_voxel_size_ <= 0.0)
    {
      throw std::invalid_argument("loop closure parameters must be positive and ordered");
    }
  }

  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odometry_ = message;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr prepareCloud(
    const sensor_msgs::msg::PointCloud2 & message) const
  {
    auto raw = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    pcl::fromROSMsg(message, *raw);
    std::vector<int> finite_indices;
    auto input = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    pcl::removeNaNFromPointCloud(*raw, *input, finite_indices);
    auto ranged = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    ranged->reserve(input->size());
    for (const auto & point : input->points) {
      const double radius = std::hypot(point.x, point.y);
      if (radius >= minimum_range_ && radius <= maximum_range_) {
        ranged->push_back(point);
      }
    }
    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.setInputCloud(ranged);
    auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    voxel.filter(*output);
    return output;
  }

  bool shouldCreateKeyframe(const rclcpp::Time & stamp, const Pose2d & pose) const
  {
    if (keyframes_.empty()) {
      return true;
    }
    const auto & previous = keyframes_.back();
    const double elapsed = (stamp - previous.stamp).seconds();
    const double distance = std::hypot(
      pose.x - previous.raw_pose.x, pose.y - previous.raw_pose.y);
    const double angle = std::abs(normalizeAngle(pose.yaw - previous.raw_pose.yaw));
    return elapsed >= keyframe_minimum_time_ &&
           (distance >= keyframe_distance_ || angle >= keyframe_angle_);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    nav_msgs::msg::Odometry::SharedPtr odometry;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odometry = latest_odometry_;
    }
    if (!odometry) {
      return;
    }
    const double sync_error = std::abs(
      stampSeconds(message->header.stamp) - stampSeconds(odometry->header.stamp));
    if (sync_error > maximum_sync_error_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Skip cloud: odometry synchronization error %.3f s", sync_error);
      return;
    }
    Pose2d raw_pose{
      odometry->pose.pose.position.x,
      odometry->pose.pose.position.y,
      yawFromQuaternion(odometry->pose.pose.orientation)};
    const rclcpp::Time stamp(message->header.stamp);
    if (!shouldCreateKeyframe(stamp, raw_pose)) {
      return;
    }
    auto cloud = prepareCloud(*message);
    if (cloud->size() < 100) {
      return;
    }

    Keyframe frame{stamp, raw_pose, cloud, scan_context_.makeDescriptor(*cloud)};
    std::vector<Eigen::MatrixXf> descriptors;
    descriptors.reserve(keyframes_.size());
    for (const auto & keyframe : keyframes_) {
      descriptors.push_back(keyframe.descriptor);
    }
    const ScanContextMatch candidate = scan_context_.findCandidate(
      frame.descriptor, descriptors);

    const int current_index = static_cast<int>(keyframes_.size());
    if (!keyframes_.empty()) {
      edges_.push_back({
        current_index - 1, current_index,
        relativePose(keyframes_.back().raw_pose, raw_pose),
        odometry_translation_weight_, odometry_rotation_weight_, false});
    }
    keyframes_.push_back(std::move(frame));
    raw_poses_.push_back(raw_pose);
    const bool loop_added = candidate && verifyLoop(candidate, current_index);
    if (!loops_.empty()) {
      optimized_poses_ = pose_graph_.optimize(raw_poses_, edges_);
    } else {
      optimized_poses_ = raw_poses_;
    }
    if (loop_added) {
      publishOptimizedMap();
    }
    publishPaths();
    publishMarkers();
    publishStatus();
  }

  bool verifyLoop(const ScanContextMatch & candidate, int current_index)
  {
    const int candidate_index = candidate.index;
    const Pose2d predicted = relativePose(
      raw_poses_[candidate_index], raw_poses_[current_index]);
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> gicp;
    gicp.setInputSource(keyframes_[current_index].cloud);
    gicp.setInputTarget(keyframes_[candidate_index].cloud);
    gicp.setMaxCorrespondenceDistance(gicp_maximum_correspondence_);
    gicp.setMaximumIterations(gicp_maximum_iterations_);
    gicp.setTransformationEpsilon(1.0e-5);
    gicp.setEuclideanFitnessEpsilon(1.0e-5);
    pcl::PointCloud<pcl::PointXYZI> aligned;
    gicp.align(aligned, poseMatrix(predicted));
    if (!gicp.hasConverged()) {
      return false;
    }
    const double fitness = gicp.getFitnessScore(gicp_maximum_correspondence_);
    const Pose2d measured = poseFromMatrix(gicp.getFinalTransformation());
    const double translation_correction = std::hypot(
      measured.x - predicted.x, measured.y - predicted.y);
    const double yaw_correction = std::abs(normalizeAngle(measured.yaw - predicted.yaw));
    if (fitness > gicp_maximum_fitness_ ||
      translation_correction > maximum_translation_correction_ ||
      yaw_correction > maximum_yaw_correction_)
    {
      RCLCPP_INFO(
        get_logger(),
        "Reject loop %d->%d: SC=%.3f GICP=%.3f correction=(%.2f m, %.1f deg)",
        candidate_index, current_index, candidate.distance, fitness,
        translation_correction, yaw_correction * 180.0 / M_PI);
      return false;
    }

    edges_.push_back({
      candidate_index, current_index, measured,
      loop_translation_weight_, loop_rotation_weight_, true});
    loops_.push_back({candidate_index, current_index, candidate.distance, fitness});
    RCLCPP_INFO(
      get_logger(), "Accept loop %d->%d: SC=%.3f GICP=%.3f",
      candidate_index, current_index, candidate.distance, fitness);
    return true;
  }

  nav_msgs::msg::Path makePath(const std::vector<Pose2d> & poses) const
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = map_frame_;
    path.poses.reserve(poses.size());
    for (std::size_t index = 0; index < poses.size(); ++index) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      if (index < keyframes_.size()) {
        pose.header.stamp = keyframes_[index].stamp;
      }
      pose.pose.position.x = poses[index].x;
      pose.pose.position.y = poses[index].y;
      pose.pose.orientation = quaternionFromYaw(poses[index].yaw);
      path.poses.push_back(pose);
    }
    return path;
  }

  void publishPaths()
  {
    raw_path_publisher_->publish(makePath(raw_poses_));
    optimized_path_publisher_->publish(makePath(optimized_poses_));
  }

  void publishMarkers()
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker edges;
    edges.header.stamp = now();
    edges.header.frame_id = map_frame_;
    edges.ns = "accepted_loop_edges";
    edges.id = 0;
    edges.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.scale.x = 0.12;
    edges.color.r = 1.0F;
    edges.color.g = 0.1F;
    edges.color.b = 0.1F;
    edges.color.a = 1.0F;
    for (const auto & loop : loops_) {
      geometry_msgs::msg::Point first;
      geometry_msgs::msg::Point second;
      first.x = optimized_poses_[loop.from].x;
      first.y = optimized_poses_[loop.from].y;
      second.x = optimized_poses_[loop.to].x;
      second.y = optimized_poses_[loop.to].y;
      edges.points.push_back(first);
      edges.points.push_back(second);
    }
    markers.markers.push_back(edges);
    marker_publisher_->publish(markers);
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr buildOptimizedMap() const
  {
    auto combined = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    for (std::size_t index = 0; index < keyframes_.size(); ++index) {
      pcl::PointCloud<pcl::PointXYZI> transformed;
      pcl::transformPointCloud(
        *keyframes_[index].cloud, transformed, poseMatrix(optimized_poses_[index]));
      *combined += transformed;
    }
    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setLeafSize(
      optimized_map_voxel_size_, optimized_map_voxel_size_, optimized_map_voxel_size_);
    voxel.setInputCloud(combined);
    auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    voxel.filter(*output);
    return output;
  }

  void publishOptimizedMap()
  {
    const auto map = buildOptimizedMap();
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(*map, message);
    message.header.stamp = now();
    message.header.frame_id = map_frame_;
    map_publisher_->publish(message);
  }

  void publishStatus()
  {
    std_msgs::msg::String message;
    message.data = "keyframes=" + std::to_string(keyframes_.size()) +
      " accepted_loops=" + std::to_string(loops_.size());
    status_publisher_->publish(message);
  }

  void onSaveMap(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (keyframes_.empty()) {
      response->success = false;
      response->message = "no keyframes available";
      return;
    }
    const auto map = buildOptimizedMap();
    const int result = pcl::io::savePCDFileBinary(optimized_map_path_, *map);
    const bool csv_saved = saveEvaluationCsv();
    response->success = result == 0 && csv_saved;
    response->message = response->success ?
      optimized_map_path_ + ", " + trajectory_csv_path_ + ", " + loop_csv_path_ :
      "failed to save PCD or evaluation CSV";
    if (response->success) {
      publishOptimizedMap();
    }
  }

  bool saveEvaluationCsv() const
  {
    std::ofstream trajectory(trajectory_csv_path_);
    if (!trajectory.is_open()) {
      return false;
    }
    trajectory << "index,stamp_s,raw_x,raw_y,raw_yaw,optimized_x,optimized_y,optimized_yaw\n";
    trajectory << std::setprecision(12);
    for (std::size_t index = 0; index < raw_poses_.size(); ++index) {
      trajectory << index << ',' << keyframes_[index].stamp.seconds() << ','
                 << raw_poses_[index].x << ',' << raw_poses_[index].y << ','
                 << raw_poses_[index].yaw << ',' << optimized_poses_[index].x << ','
                 << optimized_poses_[index].y << ',' << optimized_poses_[index].yaw << '\n';
    }
    trajectory.close();

    std::ofstream loops(loop_csv_path_);
    if (!loops.is_open()) {
      return false;
    }
    loops << "from,to,scan_context_distance,gicp_fitness\n";
    loops << std::setprecision(12);
    for (const auto & loop : loops_) {
      loops << loop.from << ',' << loop.to << ',' << loop.scan_context_distance << ','
            << loop.gicp_fitness << '\n';
    }
    return true;
  }

  std::mutex mutex_;
  nav_msgs::msg::Odometry::SharedPtr latest_odometry_;
  std::vector<Keyframe> keyframes_;
  std::vector<Pose2d> raw_poses_;
  std::vector<Pose2d> optimized_poses_;
  std::vector<PoseGraphEdge> edges_;
  std::vector<LoopRecord> loops_;
  ScanContext scan_context_;
  PoseGraph pose_graph_;

  std::string odometry_topic_;
  std::string cloud_topic_;
  std::string map_frame_;
  std::string optimized_map_path_;
  std::string trajectory_csv_path_;
  std::string loop_csv_path_;
  double keyframe_distance_;
  double keyframe_angle_;
  double keyframe_minimum_time_;
  double maximum_sync_error_;
  float voxel_size_;
  double minimum_range_;
  double maximum_range_;
  double gicp_maximum_correspondence_;
  int gicp_maximum_iterations_;
  double gicp_maximum_fitness_;
  double maximum_translation_correction_;
  double maximum_yaw_correction_;
  double odometry_translation_weight_;
  double odometry_rotation_weight_;
  double loop_translation_weight_;
  double loop_rotation_weight_;
  float optimized_map_voxel_size_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr raw_path_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr optimized_path_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
};

}  // namespace wr_loop_closure

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<wr_loop_closure::LoopClosureNode>());
  rclcpp::shutdown();
  return 0;
}
