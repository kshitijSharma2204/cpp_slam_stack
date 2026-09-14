#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::odometry {

/// @brief Points stored in a single voxel bucket.
using voxel_points_value = std::vector<slam_stack::data_types::PointXYZ_I>;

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

/// @class VoxelMap
/// @brief Spatial hash grid accumulating points bucketed by voxel, for fast local
/// nearest-neighbor lookup during scan registration.
class VoxelMap {
 public:
  /// @param voxel_size Edge length of one cubic voxel, in meters.
  VoxelMap(float voxel_size);

  VoxelMap(const VoxelMap&) = delete;
  VoxelMap& operator=(const VoxelMap&) = delete;
  VoxelMap(VoxelMap&&) = delete;
  VoxelMap& operator=(VoxelMap&&) = delete;
  ~VoxelMap() = default;

  /// @brief Bucket every point into its voxel, growing the map.
  void insert(const std::vector<slam_stack::data_types::PointXYZ_I>& points);

  /// @brief Find the closest already-inserted point within the query's voxel and its
  /// 26 neighbors.
  /// @return The closest point found, or std::nullopt if none exist in that local
  /// neighborhood (e.g. an empty map, or genuinely unexplored territory).
  std::optional<slam_stack::data_types::PointXYZ_I> getNearestNeighbor(
      const slam_stack::data_types::PointXYZ_I& query_point);

 private:
  float voxel_size_{0.0};
  std::unordered_map<VoxelKey, voxel_points_value, VoxelKeyHash> v_map_;

  /// @brief Discretize a point's continuous coordinates into its voxel address.
  VoxelKey getVoxelKey(const slam_stack::data_types::PointXYZ_I& point);

  /// @brief Squared distance; avoids a sqrt that comparison alone doesn't need.
  float getSquaredDistance(const slam_stack::data_types::PointXYZ_I& p1,
                           const slam_stack::data_types::PointXYZ_I& p2);
};

}  // namespace slam_stack::odometry