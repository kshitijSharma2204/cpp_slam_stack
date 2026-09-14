#pragma once

#include <cstddef>
#include <sophus/se3.hpp>

#include "kitti/DataTypes.hpp"

namespace slam_stack::deskew {

/// @class Deskew
/// @brief Corrects motion distortion in a raw Velodyne sweep: each point is
/// re-expressed as if the whole scan had been captured at window.trigger, using
/// OXTS velocity integrated over each point's estimated capture time.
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