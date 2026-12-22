#pragma once

// Scan Context只产生回环候选；最终接受与否必须由GICP几何复核决定。

#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace wr_loop_closure
{

struct ScanContextConfig
{
  int rings{20};
  int sectors{60};
  double maximum_radius{40.0};
  double height_offset{3.0};
  int candidate_count{10};
  int exclude_recent{30};
  double maximum_distance{0.18};
};

struct ScanContextMatch
{
  int index{-1};
  int sector_shift{0};
  double distance{std::numeric_limits<double>::infinity()};

  explicit operator bool() const {return index >= 0;}
};

class ScanContext
{
public:
  explicit ScanContext(ScanContextConfig config = {});

  Eigen::MatrixXf makeDescriptor(const pcl::PointCloud<pcl::PointXYZI> & cloud) const;
  Eigen::VectorXf makeRingKey(const Eigen::MatrixXf & descriptor) const;
  ScanContextMatch findCandidate(
    const Eigen::MatrixXf & query,
    const std::vector<Eigen::MatrixXf> & database) const;

  static std::pair<double, int> rotationInvariantDistance(
    const Eigen::MatrixXf & first, const Eigen::MatrixXf & second);

private:
  ScanContextConfig config_;
};

}  // namespace wr_loop_closure
