#include "wr_loop_closure/pose_graph.hpp"

#include <cmath>
#include <stdexcept>

#include <ceres/ceres.h>

namespace wr_loop_closure
{

namespace
{

template<typename T>
T normalizeAngleTemplate(const T & angle)
{
  return ceres::atan2(ceres::sin(angle), ceres::cos(angle));
}

class PoseGraphError
{
public:
  explicit PoseGraphError(const PoseGraphEdge & edge)
  : measurement_(edge.measurement), translation_weight_(edge.translation_weight),
    rotation_weight_(edge.rotation_weight) {}

  template<typename T>
  bool operator()(const T * const from, const T * const to, T * residual) const
  {
    const T dx = to[0] - from[0];
    const T dy = to[1] - from[1];
    const T cosine = ceres::cos(from[2]);
    const T sine = ceres::sin(from[2]);
    const T predicted_x = cosine * dx + sine * dy;
    const T predicted_y = -sine * dx + cosine * dy;
    residual[0] = T(translation_weight_) * (predicted_x - T(measurement_.x));
    residual[1] = T(translation_weight_) * (predicted_y - T(measurement_.y));
    residual[2] = T(rotation_weight_) * normalizeAngleTemplate(
      to[2] - from[2] - T(measurement_.yaw));
    return true;
  }

private:
  Pose2d measurement_;
  double translation_weight_;
  double rotation_weight_;
};

}  // namespace

double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

Pose2d relativePose(const Pose2d & from, const Pose2d & to)
{
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double cosine = std::cos(from.yaw);
  const double sine = std::sin(from.yaw);
  return {
    cosine * dx + sine * dy,
    -sine * dx + cosine * dy,
    normalizeAngle(to.yaw - from.yaw)};
}

std::vector<Pose2d> PoseGraph::optimize(
  const std::vector<Pose2d> & initial,
  const std::vector<PoseGraphEdge> & edges,
  int maximum_iterations) const
{
  if (initial.empty()) {
    return {};
  }
  std::vector<Pose2d> result = initial;
  ceres::Problem problem;
  for (auto & pose : result) {
    problem.AddParameterBlock(&pose.x, 3);
  }
  problem.SetParameterBlockConstant(&result.front().x);

  for (const auto & edge : edges) {
    if (edge.from < 0 || edge.to < 0 || edge.from >= static_cast<int>(result.size()) ||
      edge.to >= static_cast<int>(result.size()) || edge.from == edge.to)
    {
      throw std::invalid_argument("pose graph edge index is invalid");
    }
    auto * cost = new ceres::AutoDiffCostFunction<PoseGraphError, 3, 3, 3>(
      new PoseGraphError(edge));
    ceres::LossFunction * loss = edge.loop ? new ceres::HuberLoss(1.0) : nullptr;
    problem.AddResidualBlock(cost, loss, &result[edge.from].x, &result[edge.to].x);
  }

  ceres::Solver::Options options;
  options.max_num_iterations = maximum_iterations;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.minimizer_progress_to_stdout = false;
  options.num_threads = 2;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  for (auto & pose : result) {
    pose.yaw = normalizeAngle(pose.yaw);
  }
  return result;
}

}  // namespace wr_loop_closure
