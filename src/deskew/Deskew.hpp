/**
 * @file Deskew.hpp
 * @author Kshitij Sharma
 * @brief Corrects motion distortion within a raw Velodyne sweep using OXTS velocity.
 * @version 0.1
 * @date 2026-09-12
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>
#include <sophus/se3.hpp>

#include "kitti/DataTypes.hpp"

namespace slam_stack::deskew {

/// @brief Re-expresses every point as if the whole sweep were captured at
/// window.trigger, using OXTS velocity integrated over each point's capture time.
class Deskew {
 public:
  /// @brief Deskew every point in the scan in place; a no-op if it has <= 1 point.
  void deskew(slam_stack::data_types::LidarScan& scan);

 private:
  /// @brief Estimate a point's capture time by linearly interpolating its index
  /// across the sweep's [start, end] window.
  slam_stack::data_types::Timestamp getInterpolatedPointTimestamp(
      slam_stack::data_types::ScanWindow window, uint32_t index, std::size_t num_points);
};
}  // namespace slam_stack::deskew