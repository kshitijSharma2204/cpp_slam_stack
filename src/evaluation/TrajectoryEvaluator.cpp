#include "evaluation/TrajectoryEvaluator.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>

namespace slam_stack::evaluation {

TrajectoryError evaluateRelativePoseError(const std::vector<Sophus::SE3d>& estimated,
                                          const std::vector<Sophus::SE3d>& ground_truth) {
  const std::size_t n = std::min(estimated.size(), ground_truth.size());
  TrajectoryError result;
  if (n < 2) {
    return result;
  }

  double sum_translation_error = 0.0;
  double sum_squared_translation_error = 0.0;
  double sum_rotation_error_deg = 0.0;

  for (std::size_t i = 1; i < n; ++i) {
    const Sophus::SE3d delta_est = estimated[i - 1].inverse() * estimated[i];
    const Sophus::SE3d delta_gt = ground_truth[i - 1].inverse() * ground_truth[i];
    const Sophus::SE3d error = delta_gt.inverse() * delta_est;

    const double translation_error = error.translation().norm();
    const Eigen::AngleAxisd angle_axis(error.rotationMatrix());
    const double rotation_error_deg = angle_axis.angle() * 180.0 / M_PI;

    sum_translation_error += translation_error;
    sum_squared_translation_error += translation_error * translation_error;
    sum_rotation_error_deg += rotation_error_deg;
  }

  const auto step_count = static_cast<double>(n - 1);
  result.mean_translation_error = sum_translation_error / step_count;
  result.rmse_translation_error = std::sqrt(sum_squared_translation_error / step_count);
  result.mean_rotation_error_deg = sum_rotation_error_deg / step_count;
  return result;
}

SegmentError evaluateSegmentError(const std::vector<Sophus::SE3d>& estimated,
                                  const std::vector<Sophus::SE3d>& ground_truth) {
  // Lengths and start-frame stride match evaluate_odometry.cpp in the KITTI devkit.
  constexpr std::array<double, 8> kSegmentLengths{100, 200, 300, 400, 500, 600, 700, 800};
  constexpr std::size_t kStartStride = 10;

  const std::size_t n = std::min(estimated.size(), ground_truth.size());
  SegmentError result;
  if (n < 2) {
    return result;
  }

  std::vector<double> distance(n, 0.0);
  for (std::size_t i = 1; i < n; ++i) {
    distance[i] = distance[i - 1] +
                  (ground_truth[i].translation() - ground_truth[i - 1].translation()).norm();
  }

  double sum_translation = 0.0;
  double sum_rotation_deg = 0.0;
  for (std::size_t first = 0; first < n; first += kStartStride) {
    for (const double length : kSegmentLengths) {
      const auto last_it =
          std::upper_bound(distance.begin(), distance.end(), distance[first] + length);
      if (last_it == distance.end()) {
        break;  // Longer segments will not fit either.
      }
      const auto last = static_cast<std::size_t>(last_it - distance.begin());

      const Sophus::SE3d delta_est = estimated[first].inverse() * estimated[last];
      const Sophus::SE3d delta_gt = ground_truth[first].inverse() * ground_truth[last];
      const Sophus::SE3d error = delta_gt.inverse() * delta_est;

      sum_translation += error.translation().norm() / length;
      sum_rotation_deg +=
          Eigen::AngleAxisd(error.rotationMatrix()).angle() * 180.0 / M_PI / length;
      ++result.segment_count;
    }
  }

  if (result.segment_count > 0) {
    const auto count = static_cast<double>(result.segment_count);
    result.translation_percent = 100.0 * sum_translation / count;
    result.rotation_deg_per_100m = 100.0 * sum_rotation_deg / count;
  }
  return result;
}

double evaluateAbsoluteTrajectoryError(const std::vector<Sophus::SE3d>& estimated,
                                       const std::vector<Sophus::SE3d>& ground_truth) {
  const std::size_t n = std::min(estimated.size(), ground_truth.size());
  if (n < 3) {
    return 0.0;
  }

  const auto cols = static_cast<Eigen::Index>(n);
  Eigen::Matrix3Xd est(3, cols);
  Eigen::Matrix3Xd gt(3, cols);
  for (std::size_t i = 0; i < n; ++i) {
    est.col(static_cast<Eigen::Index>(i)) = estimated[i].translation();
    gt.col(static_cast<Eigen::Index>(i)) = ground_truth[i].translation();
  }

  const Eigen::Matrix4d alignment = Eigen::umeyama(est, gt, /*with_scaling=*/false);
  const Eigen::Matrix3Xd residuals =
      ((alignment.topLeftCorner<3, 3>() * est).colwise() + alignment.topRightCorner<3, 1>()) - gt;
  return std::sqrt(residuals.colwise().squaredNorm().mean());
}

}  // namespace slam_stack::evaluation
