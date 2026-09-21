#pragma once

#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/VoxelKey.hpp"

namespace slam_stack::odometry {

/// @brief Max range of the Velodyne HDL-64E, the sensor used for KITTI sequence 00.
/// The paper leaves r_max as a sensor-dependent choice, not a system parameter.
inline constexpr float kSensorMaxRange = 120.0f;

/// @brief Base voxel size v = 0.01 * r_max, per the paper's Table I.
inline constexpr float kBaseVoxelSize = 0.01f * kSensorMaxRange;

/// @brief Multiplier for the map-insertion voxel size: alpha * v, alpha in (0.0, 1.0].
/// Value matches KISS-ICP's Table I default.
inline constexpr float kMapVoxelScale = 0.5f;

/// @brief Multiplier for the registration-source voxel size: beta * v, beta in
/// [1.0, 2.0]. Value matches KISS-ICP's Table I default.
inline constexpr float kRegistrationVoxelScale = 1.5f;

class VoxelDownsample {
 public:
  VoxelDownsample(float voxel_size);

  VoxelDownsample(const VoxelDownsample&) = delete;
  VoxelDownsample& operator=(const VoxelDownsample&) = delete;
  VoxelDownsample(VoxelDownsample&&) = delete;
  VoxelDownsample& operator=(VoxelDownsample&&) = delete;
  ~VoxelDownsample() = default;

  std::vector<data_types::PointXYZ_I> downsample(
      const std::vector<slam_stack::data_types::PointXYZ_I>& points);

 private:
  float voxel_size_{0.0};
};
}  // namespace slam_stack::odometry