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

class Odometry {
 public:
  Odometry(float voxel_size, float max_range, float min_threshold);

  Odometry(const Odometry&) = delete;
  Odometry& operator=(const Odometry&) = delete;
  Odometry(Odometry&&) = delete;
  Odometry& operator=(Odometry&&) = delete;

  ~Odometry() = default;

  void processScan(slam_stack::data_types::LidarScan scan);

  /// @brief The most recently estimated sensor pose in the map/world frame.
  Sophus::SE3d getCurrentPose() const;

  /// @brief The world-frame points inserted into the map by the most recent
  /// processScan() call - the growing map, one scan's worth at a time.
  const std::vector<slam_stack::data_types::PointXYZ_I>& getLastMapPoints() const;

 private:
  VoxelMap map_;
  AdaptiveThreshold threshold_;
  VoxelDownsample map_downsampler_;
  VoxelDownsample registration_downsampler_;
  float max_range_{0.0};

  Sophus::SE3d last_pose_;
  Sophus::SE3d second_last_pose_;
  int scan_count_{0};
  std::vector<slam_stack::data_types::PointXYZ_I> last_map_points_;
};
}  // namespace slam_stack::odometry