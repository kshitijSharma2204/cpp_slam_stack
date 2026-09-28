/**
 * @file Odometry.hpp
 * @author Kshitij Sharma
 * @brief KISS-ICP-style scan-to-map LiDAR odometry: downsample, register, insert.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/AdaptiveThreshold.hpp"
#include "odometry/VoxelDownsample.hpp"
#include "odometry/VoxelMap.hpp"
#include "sophus/se3.hpp"

namespace slam_stack::odometry {

/// @brief Runtime configuration for Odometry.
struct OdometryParams {
  float voxel_size;     ///< Base voxel size v; map/registration voxel sizes scale from it.
  float max_range;      ///< Sensor's max range r_max, for map pruning and threshold updates.
  float min_threshold;  ///< AdaptiveThreshold's minimum correspondence distance.
};

/// @brief Estimates sensor pose scan by scan via point-to-map ICP, growing its own
/// VoxelMap as it goes.
class Odometry {
 public:
  /// @brief Construct with the base voxel size, sensor max range, and ICP threshold floor.
  Odometry(float voxel_size, float max_range, float min_threshold);

  Odometry(const Odometry&) = delete;
  Odometry& operator=(const Odometry&) = delete;
  Odometry(Odometry&&) = delete;
  Odometry& operator=(Odometry&&) = delete;

  ~Odometry() = default;

  /// @brief Register one scan against the map, update the pose estimate, and insert
  /// the scan's points into the map.
  void processScan(slam_stack::data_types::LidarScan scan);

  /// @brief The most recently estimated sensor pose in the map/world frame.
  Sophus::SE3d getCurrentPose() const;

  /// @brief The world-frame points inserted into the map by the most recent
  /// processScan() call - the growing map, one scan's worth at a time.
  const std::vector<slam_stack::data_types::PointXYZ_I>& getLastMapPoints() const;

 private:
  VoxelMap map_;                              ///< Accumulated map, registered against each scan.
  AdaptiveThreshold threshold_;               ///< Running ICP correspondence threshold.
  VoxelDownsample map_downsampler_;           ///< Downsamples scans before map insertion.
  VoxelDownsample registration_downsampler_;  ///< Further downsamples for registration.
  float max_range_{0.0};                      ///< Sensor max range, for map pruning.

  Sophus::SE3d last_pose_;         ///< Most recent estimated pose.
  Sophus::SE3d second_last_pose_;  ///< Prior pose, for constant-velocity prediction.
  int scan_count_{0};              ///< Number of processScan() calls so far.
  std::vector<slam_stack::data_types::PointXYZ_I> last_map_points_;  ///< Last scan's map points.
};
}  // namespace slam_stack::odometry