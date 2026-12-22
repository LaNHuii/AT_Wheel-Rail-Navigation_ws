#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "wr_loop_closure/pose_graph.hpp"

TEST(PoseGraph, LoopConstraintReducesClosureError)
{
  using wr_loop_closure::Pose2d;
  using wr_loop_closure::PoseGraphEdge;
  std::vector<Pose2d> initial{
    {0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {5.2, 5.0, 1.57},
    {0.4, 5.2, 3.14}, {0.8, -0.6, -1.50}};
  std::vector<PoseGraphEdge> edges;
  for (int index = 1; index < static_cast<int>(initial.size()); ++index) {
    edges.push_back({
      index - 1, index,
      wr_loop_closure::relativePose(initial[index - 1], initial[index]),
      5.0, 5.0, false});
  }
  edges.push_back({4, 0, {0.0, 0.0, 0.0}, 20.0, 20.0, true});
  const double before = std::hypot(initial.back().x, initial.back().y);
  wr_loop_closure::PoseGraph graph;
  const auto optimized = graph.optimize(initial, edges);
  const double after = std::hypot(optimized.back().x, optimized.back().y);
  EXPECT_LT(after, before);
  EXPECT_LT(after, 0.25);
}

TEST(PoseGraph, RelativePoseUsesSourceFrame)
{
  const auto relative = wr_loop_closure::relativePose(
    {1.0, 2.0, M_PI_2}, {1.0, 3.0, M_PI_2});
  EXPECT_NEAR(relative.x, 1.0, 1.0e-9);
  EXPECT_NEAR(relative.y, 0.0, 1.0e-9);
  EXPECT_NEAR(relative.yaw, 0.0, 1.0e-9);
}
