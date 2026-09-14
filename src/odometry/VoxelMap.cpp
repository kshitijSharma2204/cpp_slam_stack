#include "odometry/VoxelMap.hpp"

#include <algorithm>
#include <cmath>

namespace slam_stack::odometry {

VoxelMap::VoxelMap(float voxel_size) : voxel_size_{voxel_size} { this->v_map_.clear(); }

VoxelKey VoxelMap::getVoxelKey(const slam_stack::data_types::PointXYZ_I& point) {
  // floor (not truncation) so negative coordinates round toward the correct voxel.
  return VoxelKey{static_cast<int>(std::floor(point.x / this->voxel_size_)),
                  static_cast<int>(std::floor(point.y / this->voxel_size_)),
                  static_cast<int>(std::floor(point.z / this->voxel_size_))};
}

float VoxelMap::getSquaredDistance(const slam_stack::data_types::PointXYZ_I& p1,
                                   const slam_stack::data_types::PointXYZ_I& p2) {
  const float dx = p1.x - p2.x;
  const float dy = p1.y - p2.y;
  const float dz = p1.z - p2.z;

  return (dx * dx) + (dy * dy) + (dz * dz);
}

void VoxelMap::insert(const std::vector<slam_stack::data_types::PointXYZ_I>& points) {
  for (const auto& point : points) {
    v_map_[this->getVoxelKey(point)].push_back(point);
  }
}

std::optional<slam_stack::data_types::PointXYZ_I> VoxelMap::getNearestNeighbor(
    const slam_stack::data_types::PointXYZ_I& query_point) {
  auto key = this->getVoxelKey(query_point);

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
            auto dist = this->getSquaredDistance(query_point, p);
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
}  // namespace slam_stack::odometry