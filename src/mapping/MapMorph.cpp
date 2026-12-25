#include "mapping/MapMorph.hpp"

#include <tsl/robin_set.h>

#include <algorithm>
#include <numeric>
#include <utility>

#include "odometry/PointUtils.hpp"
#include "odometry/VoxelKey.hpp"

namespace slam_stack::mapping {

namespace {

constexpr float kVoxelGrowth = 1.2f;

/// @brief A displayed point and the scan whose correction moves it.
struct ScanPoint {
  data_types::PointXYZ_I point;
  std::size_t scan;
};

using VoxelSet = tsl::robin_set<odometry::VoxelKey, odometry::VoxelKeyHash>;

}  // namespace

MapMorph buildMapMorph(const std::vector<std::vector<data_types::PointXYZ_I>>& map_updates,
                       const std::vector<Sophus::SE3d>& original,
                       const std::vector<Sophus::SE3d>& corrected, float voxel_size_m,
                       std::size_t max_points, const PointFilter& keep) {
  if (map_updates.size() != original.size() || original.size() != corrected.size() ||
      !(voxel_size_m > 0.0f) || max_points == 0) {
    return {};
  }

  VoxelSet occupied;
  std::vector<ScanPoint> kept;
  for (std::size_t scan = 0; scan < map_updates.size(); ++scan) {
    for (const auto& point : map_updates[scan]) {
      if (keep(point, scan) &&
          occupied.insert(odometry::computeVoxelKey(point, voxel_size_m)).second) {
        kept.push_back({point, scan});
      }
    }
  }

  while (kept.size() > max_points) {
    voxel_size_m *= kVoxelGrowth;
    occupied.clear();
    std::erase_if(kept, [&](const ScanPoint& p) {
      return !occupied.insert(odometry::computeVoxelKey(p.point, voxel_size_m)).second;
    });
  }

  std::vector<Sophus::SE3d> corrections;
  corrections.reserve(original.size());
  for (std::size_t i = 0; i < original.size(); ++i) {
    corrections.push_back(corrected[i] * original[i].inverse());
  }

  MapMorph morph;
  morph.start.reserve(kept.size());
  morph.end.reserve(kept.size());
  for (const auto& p : kept) {
    const Eigen::Vector3d position = odometry::toEigenVector3d(p.point);
    morph.start.push_back(position);
    morph.end.push_back(corrections[p.scan] * position);
  }

  morph.scan_end.assign(map_updates.size(), 0);
  for (const auto& p : kept) {
    ++morph.scan_end[p.scan];
  }
  std::partial_sum(morph.scan_end.begin(), morph.scan_end.end(), morph.scan_end.begin());
  return morph;
}

void interpolate(const std::vector<Eigen::Vector3d>& start,
                 const std::vector<Eigen::Vector3d>& end, double fraction,
                 std::vector<Eigen::Vector3d>& out) {
  const std::size_t count = std::min(start.size(), end.size());
  out.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    out[i] = (1.0 - fraction) * start[i] + fraction * end[i];
  }
}

double smoothStep(double t) {
  t = std::clamp(t, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

}  // namespace slam_stack::mapping
