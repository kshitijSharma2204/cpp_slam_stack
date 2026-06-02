#include "preprocessor/Preprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::preprocessor {

Preprocessor::Preprocessor(const PreprocessorParams& params) : params_{params} {}

slam_stack::data_types::LidarScan Preprocessor::preprocess(
    slam_stack::data_types::LidarScan scan) noexcept {
  stats_ = PreprocessingStats{};
  stats_.points_in = scan.points.size();

  if (params_.enable_reject_invalid_filter) {
    rejectInvalid(scan);
  }
  if (params_.enable_reject_out_of_range_filter) {
    filterRange(scan);
  }
  if (params_.enable_downsampling_filter) {
    voxelDownsample(scan);
  }

  return scan;
}

PreprocessingStats Preprocessor::stats() const { return stats_; }

void Preprocessor::rejectInvalid(slam_stack::data_types::LidarScan& scan) {
  const std::size_t before = scan.points.size();

  std::erase_if(scan.points, [](const slam_stack::data_types::PointXYZ_I& p) {
    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
  });

  stats_.invalids_rejected = before - scan.points.size();
}

void Preprocessor::filterRange(slam_stack::data_types::LidarScan& scan) {
  const std::size_t before = scan.points.size();

  float min_range = params_.min_range;
  float max_range = params_.max_range;

  if (max_range <= min_range || max_range <= 0) {
    return;
  }

  std::erase_if(scan.points, [min_sq = min_range * min_range, max_sq = max_range * max_range](
                                 const slam_stack::data_types::PointXYZ_I& p) {
    const float dist_sq = p.x * p.x + p.y * p.y + p.z * p.z;
    return dist_sq < min_sq || dist_sq > max_sq;
  });

  stats_.out_of_range_rejected = before - scan.points.size();
}

void Preprocessor::voxelDownsample(slam_stack::data_types::LidarScan& scan) {
  if (params_.voxel_size <= 0.0f) {
    return;
  }

  const float inv = 1.0f / params_.voxel_size;
  constexpr uint64_t mask = 0x1FFFFF;

  auto voxelKey = [&](const slam_stack::data_types::PointXYZ_I& p) -> uint64_t {
    const int i = static_cast<int>(std::floor(p.x * inv));
    const int j = static_cast<int>(std::floor(p.y * inv));
    const int k = static_cast<int>(std::floor(p.z * inv));
    return ((static_cast<uint64_t>(i) & mask) << 42) | ((static_cast<uint64_t>(j) & mask) << 21) |
           ((static_cast<uint64_t>(k) & mask));
  };

  std::unordered_map<uint64_t, std::vector<slam_stack::data_types::PointXYZ_I>> voxels;
  for (const auto& p : scan.points) {
    voxels[voxelKey(p)].push_back(p);
  }

  std::vector<slam_stack::data_types::PointXYZ_I> downsampled;
  downsampled.reserve(voxels.size());

  for (const auto& [key, pts] : voxels) {
    slam_stack::data_types::PointXYZ_I centroid{};
    for (const auto& p : pts) {
      centroid.x += p.x;
      centroid.y += p.y;
      centroid.z += p.z;
      centroid.intensity += p.intensity;
    }
    const float n = static_cast<float>(pts.size());
    centroid.x /= n;
    centroid.y /= n;
    centroid.z /= n;
    centroid.intensity /= n;
    downsampled.push_back(centroid);
  }

  stats_.downsampled_to = downsampled.size();
  scan.points = std::move(downsampled);
}
}  // namespace slam_stack::preprocessor