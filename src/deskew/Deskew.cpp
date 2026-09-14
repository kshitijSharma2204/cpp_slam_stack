#include "deskew/Deskew.hpp"

#include <Eigen/Dense>
#include <cstddef>
#include <sophus/se3.hpp>

namespace slam_stack::deskew {

slam_stack::data_types::Timestamp Deskew::getInterpolatedPointTimestamp(
    slam_stack::data_types::ScanWindow window, uint32_t index, std::size_t num_points) {
  const std::chrono::nanoseconds point_timestamp =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          window.start.since_epoch + (static_cast<double>(index) / (num_points - 1)) *
                                         (window.end.since_epoch - window.start.since_epoch));
  return slam_stack::data_types::Timestamp{point_timestamp};
}

void Deskew::deskew(slam_stack::data_types::LidarScan& scan) {
  // num_points - 1 == 0 would make the interpolation ratio divide by zero (UB, not
  // NaN - confirmed under ubsan); nothing meaningful to interpolate with <= 1 point.
  if (scan.points.size() <= 1) {
    return;
  }
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    slam_stack::data_types::Timestamp point_timestamp =
        this->getInterpolatedPointTimestamp(scan.window, i, scan.points.size());

    const std::chrono::nanoseconds dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
        point_timestamp.since_epoch - scan.window.trigger.since_epoch);

    const double dt_seconds = std::chrono::duration<double>(dt).count();

    // Translation first, rotation last - matches Sophus::SE3d::Tangent's convention.
    Eigen::Matrix<double, 6, 1> xi;
    xi << dt_seconds * scan.oxts.vf, dt_seconds * scan.oxts.vl, dt_seconds * scan.oxts.vu,
        dt_seconds * scan.oxts.wf, dt_seconds * scan.oxts.wl, dt_seconds * scan.oxts.wu;

    // Applied directly (not inverted): dt = t_i - trigger, so exp(xi) already maps a
    // point from its capture-time frame into the trigger-time frame.
    Sophus::SE3d point_transform = Sophus::SE3d::exp(xi);

    Eigen::Vector3d p_raw;
    p_raw << scan.points[i].x, scan.points[i].y, scan.points[i].z;

    Eigen::Vector3d p_corrected = point_transform * p_raw;

    scan.points[i].x = p_corrected.x();
    scan.points[i].y = p_corrected.y();
    scan.points[i].z = p_corrected.z();
  }
}
}  // namespace slam_stack::deskew