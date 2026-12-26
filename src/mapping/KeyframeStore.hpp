/**
 * @file KeyframeStore.hpp
 * @author Kshitij Sharma
 * @brief Selects sparse keyframes from the odometry stream for a SLAM back end.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>
#include <sophus/se3.hpp>
#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/VoxelDownsample.hpp"

namespace slam_stack::mapping {

/// @brief When to create a keyframe and how densely to store its scan.
struct KeyframeParams {
  double min_translation_m{3.0};  ///< Distance from the last keyframe that triggers a new one.
  double min_rotation_deg{15.0};  ///< Rotation from the last keyframe that triggers a new one.
  float voxel_size{1.0f};         ///< Voxel edge used to thin the stored scan, in meters.
};

/// @brief One retained pose and its scan. Points stay in the sensor frame, so correcting
/// the pose later moves them without rewriting them.
struct Keyframe {
  std::size_t trajectory_index{0};  ///< Index of this pose in the full trajectory.
  Sophus::SE3d pose;                ///< Odometry pose, world_from_sensor.
  std::vector<data_types::PointXYZ_I> points;  ///< Thinned scan, sensor frame.
};

/// @brief Accumulates keyframes as poses arrive in order.
class KeyframeStore {
 public:
  /// @brief Construct with the selection thresholds.
  explicit KeyframeStore(const KeyframeParams& params);

  KeyframeStore(const KeyframeStore&) = delete;
  KeyframeStore& operator=(const KeyframeStore&) = delete;
  KeyframeStore(KeyframeStore&&) = delete;
  KeyframeStore& operator=(KeyframeStore&&) = delete;
  ~KeyframeStore() = default;

  /// @brief Store this pose if it is the first, or moved or turned enough since the last
  /// keyframe. world_points are only read when it is stored.
  /// @return Whether a keyframe was created.
  bool maybeAdd(std::size_t trajectory_index, const Sophus::SE3d& pose,
                const std::vector<data_types::PointXYZ_I>& world_points);

  /// @brief Keyframes in trajectory order.
  const std::vector<Keyframe>& keyframes() const;

 private:
  bool isFarEnough(const Sophus::SE3d& pose) const;

  KeyframeParams params_;                  ///< Selection thresholds.
  odometry::VoxelDownsample downsampler_;  ///< Thins each stored scan.
  std::vector<Keyframe> keyframes_;        ///< Selected so far.
};

}  // namespace slam_stack::mapping
