#pragma once

#include <cstddef>

#include <sophus/se3.hpp>

#include "kitti/DataTypes.hpp"

namespace slam_stack::deskew {

// basically deskew works per point
// interpolate the per point timestamp using start, end, trigger
// per point dt = ti - trigger
//
class Deskew {
 public:
  void deskew(slam_stack::data_types::LidarScan& scan);

 private:
  slam_stack::data_types::Timestamp getInterpolatedPointTimestamp(
      slam_stack::data_types::ScanWindow window, uint32_t index, std::size_t num_points);
};
}  // namespace slam_stack::deskew