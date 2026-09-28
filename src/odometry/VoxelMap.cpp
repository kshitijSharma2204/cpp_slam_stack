#include "odometry/VoxelMap.hpp"

#include <algorithm>
#include <cmath>

namespace slam_stack::odometry {

VoxelMap::VoxelMap(float voxel_size, float max_range, int max_points_per_voxel)
    : voxel_size_{voxel_size}, max_range_{max_range}, max_points_per_voxel_{max_points_per_voxel} {
  this->v_map_.clear();
}

void VoxelMap::insert(const std::vector<slam_stack::data_types::PointXYZ_I>& points) {
  for (const auto& point : points) {
    auto& bucket = v_map_[computeVoxelKey(point, voxel_size_)];
    if (static_cast<int>(bucket.size()) < max_points_per_voxel_) {
      bucket.push_back(point);
    }
  }
}

std::optional<slam_stack::data_types::PointXYZ_I> VoxelMap::getNearestNeighbor(
    const slam_stack::data_types::PointXYZ_I& query_point) {
  auto key = computeVoxelKey(query_point, voxel_size_);

  std::optional<slam_stack::data_types::PointXYZ_I> best_point = std::nullopt;
  float best_distance_squared = std::numeric_limits<float>::max();

  std::vector<int> dir{-1, 0, 1};

  // Search the query's own voxel plus all 26 neighbors (face, edge, and corner
  // adjacent), so a point near a voxel boundary still finds its true nearest match.
  for (const int& i : dir) {
    for (const int& j : dir) {
      for (const int& k : dir) {
        auto neighbor_key = VoxelKey{key.x + i, key.y + j, key.z + k};

        // find(), not operator[]: a read-only lookup must not insert an empty bucket.
        if (v_map_.find(neighbor_key) != v_map_.end()) {
          for (const auto& p : v_map_.at(neighbor_key)) {
            auto dist = getSquaredDistance(query_point, p);
            if (dist < best_distance_squared) {
              best_distance_squared = dist;
              best_point = p;
            }
          }
        }
      }
    }
  }
  return best_point;
}

void VoxelMap::removeFarVoxels(const slam_stack::data_types::PointXYZ_I& current_position) {
  // tsl::robin_map has no std::erase_if overload (that's specific to std:: containers),
  // so this iterates and erases manually instead.
  const float max_range_squared = max_range_ * max_range_;
  for (auto it = v_map_.begin(); it != v_map_.end();) {
    const VoxelKey& key = it->first;
    const float center_x = (static_cast<float>(key.x) + 0.5f) * voxel_size_;
    const float center_y = (static_cast<float>(key.y) + 0.5f) * voxel_size_;
    const float center_z = (static_cast<float>(key.z) + 0.5f) * voxel_size_;
    const float dx = center_x - current_position.x;
    const float dy = center_y - current_position.y;
    const float dz = center_z - current_position.z;
    if ((dx * dx + dy * dy + dz * dz) > max_range_squared) {
      it = v_map_.erase(it);
    } else {
      ++it;
    }
  }
}
}  // namespace slam_stack::odometry