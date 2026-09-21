#include "odometry/VoxelDownsample.hpp"

#include <unordered_map>

namespace slam_stack::odometry {

VoxelDownsample::VoxelDownsample(float voxel_size) : voxel_size_{voxel_size} {}

std::vector<data_types::PointXYZ_I> VoxelDownsample::downsample(
    const std::vector<slam_stack::data_types::PointXYZ_I>& points) {
  std::vector<slam_stack::data_types::PointXYZ_I> result;
  // Value is a single point, not a bucket: per the paper, keep only the first point
  // inserted per voxel rather than averaging - centroid computation was found to
  // introduce discretization errors.
  std::unordered_map<VoxelKey, slam_stack::data_types::PointXYZ_I, VoxelKeyHash> v_map;

  for (const auto& point : points) {
    auto key = computeVoxelKey(point, this->voxel_size_);
    v_map.try_emplace(key, point);  // no-op if key already present - keeps the first point
  }

  for (const auto& bucket : v_map) {
    result.push_back(bucket.second);
  }

  return result;
}

}  // namespace slam_stack::odometry