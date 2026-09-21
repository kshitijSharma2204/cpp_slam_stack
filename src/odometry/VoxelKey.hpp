#pragma once

#include <cmath>
#include <cstddef>
#include <functional>

#include "kitti/DataTypes.hpp"

namespace slam_stack::odometry {

/// @struct VoxelKey
/// @brief Discrete grid-cell address a point falls into, given some voxel size.
struct VoxelKey {
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const VoxelKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

/// @struct VoxelKeyHash
/// @brief std::hash has no default specialization for a custom struct; combines the
/// three integer fields into one hash so VoxelKey can key an unordered_map.
struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& key) const {
    std::size_t h = std::hash<int>{}(key.x);
    h ^= std::hash<int>{}(key.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int>{}(key.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

/// @brief Discretize a point's continuous coordinates into its voxel address.
inline VoxelKey computeVoxelKey(const slam_stack::data_types::PointXYZ_I& point,
                                float voxel_size) {
  // floor (not truncation) so negative coordinates round toward the correct voxel.
  return VoxelKey{static_cast<int>(std::floor(point.x / voxel_size)),
                  static_cast<int>(std::floor(point.y / voxel_size)),
                  static_cast<int>(std::floor(point.z / voxel_size))};
}

}  // namespace slam_stack::odometry
