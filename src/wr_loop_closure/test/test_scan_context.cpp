#include <cmath>

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include "wr_loop_closure/scan_context.hpp"

namespace
{

pcl::PointCloud<pcl::PointXYZI> makeStructuredCloud()
{
  pcl::PointCloud<pcl::PointXYZI> cloud;
  for (int index = 0; index < 400; ++index) {
    const double angle = 2.0 * M_PI * index / 400.0;
    pcl::PointXYZI point;
    point.x = static_cast<float>((6.0 + 1.5 * std::sin(3.0 * angle)) * std::cos(angle));
    point.y = static_cast<float>((6.0 + 1.5 * std::sin(3.0 * angle)) * std::sin(angle));
    point.z = static_cast<float>(0.5 + std::sin(5.0 * angle));
    cloud.push_back(point);
  }
  return cloud;
}

}  // namespace

TEST(ScanContext, RotationInvariantDescriptorMatchesRevisitedPlace)
{
  wr_loop_closure::ScanContextConfig config;
  config.exclude_recent = 0;
  config.maximum_distance = 0.25;
  wr_loop_closure::ScanContext scan_context(config);
  const auto original = makeStructuredCloud();
  pcl::PointCloud<pcl::PointXYZI> rotated;
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.rotate(Eigen::AngleAxisf(0.7F, Eigen::Vector3f::UnitZ()));
  pcl::transformPointCloud(original, rotated, transform);

  const auto first = scan_context.makeDescriptor(original);
  const auto second = scan_context.makeDescriptor(rotated);
  const auto [distance, shift] = wr_loop_closure::ScanContext::rotationInvariantDistance(
    first, second);
  EXPECT_LT(distance, 0.12);
  EXPECT_GE(shift, 0);
}

TEST(ScanContext, RecentFramesAreExcluded)
{
  wr_loop_closure::ScanContextConfig config;
  config.exclude_recent = 2;
  wr_loop_closure::ScanContext scan_context(config);
  const auto descriptor = scan_context.makeDescriptor(makeStructuredCloud());
  std::vector<Eigen::MatrixXf> database{descriptor, descriptor};
  EXPECT_FALSE(scan_context.findCandidate(descriptor, database));
}
