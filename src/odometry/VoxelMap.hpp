/**
 * @file VoxelMap.hpp
 * @author Kshitij Sharma
 * @brief Spatial hash grid of points, used for local nearest-neighbor ICP lookups.
 * @version 0.1
 * @date 2026-09-13
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <limits>
#include <optional>
#include <vector>

#include <tsl/robin_map.h>

#include "kitti/DataTypes.hpp"
#include "odometry/PointUtils.hpp"
#include "odometry/VoxelKey.hpp"

namespace slam_stack::odometry {

/// @brief Spatial hash grid accumulating points bucketed by voxel, for fast local
/// nearest-neighbor lookup during scan registration.
class VoxelMap {
 public:
  /// @brief Builds an empty map with the given voxel size, pruning range, and
  /// per-voxel point cap (max_points_per_voxel defaults to the paper's N_max = 20).
  VoxelMap(float voxel_size, float max_range = std::numeric_limits<float>::max(),
           int max_points_per_voxel = 20);

  VoxelMap(const VoxelMap&) = delete;
  VoxelMap& operator=(const VoxelMap&) = delete;
  VoxelMap(VoxelMap&&) = delete;
  VoxelMap& operator=(VoxelMap&&) = delete;
  ~VoxelMap() = default;

  /// @brief Buckets every point into its voxel, dropping any past a voxel's
  /// max_points_per_voxel cap instead of growing that bucket further.
  void insert(const std::vector<slam_stack::data_types::PointXYZ_I>& points);

  /// @brief Finds the closest inserted point in the query's voxel and its 26
  /// neighbors, or nullopt if that local neighborhood is empty.
  std::optional<slam_stack::data_types::PointXYZ_I> getNearestNeighbor(
      const slam_stack::data_types::PointXYZ_I& query_point);

  /// @brief Erase every voxel whose center is farther than max_range from
  /// current_position, bounding the map's size over a long drive.
  void removeFarVoxels(const slam_stack::data_types::PointXYZ_I& current_position);

 private:
  float voxel_size_{0.0};         ///< Edge length of one cubic voxel, in meters.
  float max_range_{0.0};          ///< Pruning radius used by removeFarVoxels().
  int max_points_per_voxel_{20};  ///< Cap on points held per voxel.
  tsl::robin_map<VoxelKey, std::vector<slam_stack::data_types::PointXYZ_I>, VoxelKeyHash>
      v_map_;  ///< Voxel address to its bucket of points.
};

}  // namespace slam_stack::odometry