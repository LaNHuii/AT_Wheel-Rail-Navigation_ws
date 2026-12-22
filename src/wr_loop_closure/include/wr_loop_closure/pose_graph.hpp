#pragma once

// 轮轨底盘在水泥通道上的全局地图按SE(2)位姿图优化，保留FAST-LIO为前端。

#include <vector>

namespace wr_loop_closure
{

struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct PoseGraphEdge
{
  int from{0};
  int to{0};
  Pose2d measurement;
  double translation_weight{1.0};
  double rotation_weight{1.0};
  bool loop{false};
};

double normalizeAngle(double angle);
Pose2d relativePose(const Pose2d & from, const Pose2d & to);

class PoseGraph
{
public:
  std::vector<Pose2d> optimize(
    const std::vector<Pose2d> & initial,
    const std::vector<PoseGraphEdge> & edges,
    int maximum_iterations = 80) const;
};

}  // namespace wr_loop_closure
