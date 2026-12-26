#include "loop_closure/ScanContext.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slam_stack::loop_closure {

namespace {
constexpr double kTwoPi = 2.0 * std::numbers::pi;
}

ScanContext describeScan(const std::vector<data_types::PointXYZ_I>& points) {
  ScanContext context;
  context.heights.setZero();

  for (const auto& point : points) {
    const double radius = std::hypot(point.x, point.y);
    const double height = point.z + kHeightOffset;
    if (radius >= kMaxRadius || height <= 0.0) {
      continue;
    }
    double azimuth = std::atan2(point.y, point.x);
    if (azimuth < 0.0) {
      azimuth += kTwoPi;
    }
    const int ring = static_cast<int>(radius / kMaxRadius * kRings);
    const int sector = std::min(static_cast<int>(azimuth / kTwoPi * kSectors), kSectors - 1);
    double& cell = context.heights(ring, sector);
    cell = std::max(cell, height);
  }

  context.ring_key = (context.heights.array() > 0.0).cast<double>().rowwise().mean();
  return context;
}

ScanContextMatch matchScanContexts(const ScanContext& reference, const ScanContext& query) {
  // Normalized columns turn each cosine into a dot product, computed once per pair.
  auto normalized = [](const ScanContext& context) {
    auto columns = context.heights;
    for (int c = 0; c < kSectors; ++c) {
      const double norm = columns.col(c).norm();
      if (norm > 0.0) {
        columns.col(c) /= norm;
      }
    }
    return columns;
  };
  const Eigen::Matrix<double, kSectors, kSectors> similarity =
      normalized(reference).transpose() * normalized(query);

  ScanContextMatch best;
  for (int shift = 0; shift < kSectors; ++shift) {
    double sum = 0.0;
    int compared = 0;
    for (int c = 0; c < kSectors; ++c) {
      const double cosine = similarity((c + shift) % kSectors, c);
      if (cosine > 0.0) {
        sum += cosine;
        ++compared;
      }
    }
    // Too few shared columns would let a sliver of agreement look like a match.
    if (compared < kSectors / 2) {
      continue;
    }
    const double distance = 1.0 - sum / compared;
    if (distance < best.distance) {
      best.distance = distance;
      best.yaw_rad = shift * kTwoPi / kSectors;
    }
  }
  return best;
}

}  // namespace slam_stack::loop_closure
