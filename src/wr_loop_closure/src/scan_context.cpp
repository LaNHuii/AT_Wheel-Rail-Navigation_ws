#include "wr_loop_closure/scan_context.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace wr_loop_closure
{

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
}

ScanContext::ScanContext(ScanContextConfig config)
: config_(std::move(config))
{
  if (config_.rings <= 0 || config_.sectors <= 0 || config_.maximum_radius <= 0.0 ||
    config_.candidate_count <= 0 || config_.exclude_recent < 0)
  {
    throw std::invalid_argument("invalid Scan Context configuration");
  }
}

Eigen::MatrixXf ScanContext::makeDescriptor(
  const pcl::PointCloud<pcl::PointXYZI> & cloud) const
{
  Eigen::MatrixXf descriptor = Eigen::MatrixXf::Constant(
    config_.rings, config_.sectors, -std::numeric_limits<float>::infinity());
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const double radius = std::hypot(point.x, point.y);
    if (radius <= 0.05 || radius > config_.maximum_radius) {
      continue;
    }
    double angle = std::atan2(point.y, point.x);
    if (angle < 0.0) {
      angle += kTwoPi;
    }
    const int ring = std::min(
      config_.rings - 1,
      static_cast<int>(radius / config_.maximum_radius * config_.rings));
    const int sector = std::min(
      config_.sectors - 1,
      static_cast<int>(angle / kTwoPi * config_.sectors));
    descriptor(ring, sector) = std::max(
      descriptor(ring, sector), static_cast<float>(point.z + config_.height_offset));
  }
  for (int row = 0; row < descriptor.rows(); ++row) {
    for (int column = 0; column < descriptor.cols(); ++column) {
      if (!std::isfinite(descriptor(row, column))) {
        descriptor(row, column) = 0.0F;
      }
    }
  }
  return descriptor;
}

Eigen::VectorXf ScanContext::makeRingKey(const Eigen::MatrixXf & descriptor) const
{
  return descriptor.rowwise().mean();
}

std::pair<double, int> ScanContext::rotationInvariantDistance(
  const Eigen::MatrixXf & first, const Eigen::MatrixXf & second)
{
  if (first.rows() != second.rows() || first.cols() != second.cols()) {
    throw std::invalid_argument("Scan Context descriptor dimensions differ");
  }
  double best_distance = std::numeric_limits<double>::infinity();
  int best_shift = 0;
  for (int shift = 0; shift < first.cols(); ++shift) {
    double similarity_sum = 0.0;
    int comparable_columns = 0;
    for (int column = 0; column < first.cols(); ++column) {
      const int shifted_column = (column + shift) % first.cols();
      const auto first_column = first.col(column);
      const auto second_column = second.col(shifted_column);
      const double denominator = first_column.norm() * second_column.norm();
      if (denominator <= 1.0e-6) {
        continue;
      }
      similarity_sum += first_column.dot(second_column) / denominator;
      ++comparable_columns;
    }
    if (comparable_columns == 0) {
      continue;
    }
    const double distance = 1.0 - similarity_sum / comparable_columns;
    if (distance < best_distance) {
      best_distance = distance;
      best_shift = shift;
    }
  }
  return {best_distance, best_shift};
}

ScanContextMatch ScanContext::findCandidate(
  const Eigen::MatrixXf & query,
  const std::vector<Eigen::MatrixXf> & database) const
{
  const int searchable = static_cast<int>(database.size()) - config_.exclude_recent;
  if (searchable <= 0) {
    return {};
  }
  const Eigen::VectorXf query_key = makeRingKey(query);
  std::vector<std::pair<double, int>> ring_candidates;
  ring_candidates.reserve(searchable);
  for (int index = 0; index < searchable; ++index) {
    const double distance = (query_key - makeRingKey(database[index])).norm();
    ring_candidates.emplace_back(distance, index);
  }
  const int keep = std::min(config_.candidate_count, searchable);
  std::partial_sort(
    ring_candidates.begin(), ring_candidates.begin() + keep, ring_candidates.end());

  ScanContextMatch best;
  for (int candidate = 0; candidate < keep; ++candidate) {
    const int index = ring_candidates[candidate].second;
    const auto [distance, shift] = rotationInvariantDistance(query, database[index]);
    if (distance < best.distance) {
      best = {index, shift, distance};
    }
  }
  if (best.distance > config_.maximum_distance) {
    return {};
  }
  return best;
}

}  // namespace wr_loop_closure
