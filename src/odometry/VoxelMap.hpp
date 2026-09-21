#pragma once

#include <limits>
#include <optional>
#include <unordered_map>
#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/PointUtils.hpp"
#include "odometry/VoxelKey.hpp"

namespace slam_stack::odometry {

/// @class VoxelMap
/// @brief Spatial hash grid accumulating points bucketed by voxel, for fast local
/// nearest-neighbor lookup during scan registration.
class VoxelMap {
 public:
  /// @param voxel_size Edge length of one cubic voxel, in meters.
  /// @param max_range Voxels farther than this from the current pose estimate are
  /// pruned by removeFarVoxels(); defaults to effectively unbounded (no pruning).
  /// @param max_points_per_voxel A voxel already holding this many points is not
  /// updated further by insert(); matches the paper's default of N_max = 20.
  VoxelMap(float voxel_size, float max_range = std::numeric_limits<float>::max(),
           int max_points_per_voxel = 20);

  VoxelMap(const VoxelMap&) = delete;
  VoxelMap& operator=(const VoxelMap&) = delete;
  VoxelMap(VoxelMap&&) = delete;
  VoxelMap& operator=(VoxelMap&&) = delete;
  ~VoxelMap() = default;

  /// @brief Bucket every point into its voxel, growing the map. A voxel already
  /// holding max_points_per_voxel points is left unchanged - further points routed
  /// to it are dropped.
  void insert(const std::vector<slam_stack::data_types::PointXYZ_I>& points);

  /// @brief Find the closest already-inserted point within the query's voxel and its
  /// 26 neighbors.
  /// @return The closest point found, or std::nullopt if none exist in that local
  /// neighborhood (e.g. an empty map, or genuinely unexplored territory).
  std::optional<slam_stack::data_types::PointXYZ_I> getNearestNeighbor(
      const slam_stack::data_types::PointXYZ_I& query_point);

  /// @brief Erase every voxel whose center is farther than max_range from
  /// current_position, bounding the map's size over a long drive.
  void removeFarVoxels(const slam_stack::data_types::PointXYZ_I& current_position);

 private:
  float voxel_size_{0.0};
  float max_range_{0.0};
  int max_points_per_voxel_{20};
  std::unordered_map<VoxelKey, std::vector<slam_stack::data_types::PointXYZ_I>, VoxelKeyHash>
      v_map_;
};

}  // namespace slam_stack::odometry