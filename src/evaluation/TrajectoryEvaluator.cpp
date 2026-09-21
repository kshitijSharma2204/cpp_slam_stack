#include "evaluation/TrajectoryEvaluator.hpp"

#include <Eigen/Geometry>
#include <algorithm>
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

}  // namespace slam_stack::evaluation
