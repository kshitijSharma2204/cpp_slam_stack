/**
 * @file TrajectoryEvaluator.hpp
 * @author Kshitij Sharma
 * @brief Compares an estimated trajectory against ground truth via relative pose
 * error (RPE): the per-step motion error, rather than absolute position error, so a
 * constant frame offset between the two trajectories does not bias the result.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <sophus/se3.hpp>
#include <vector>

namespace slam_stack::evaluation {

/// @brief Aggregated relative pose error over a trajectory pair.
struct TrajectoryError {
  double mean_translation_error{0.0};      ///< Mean per-step translation error, in meters.
  double rmse_translation_error{0.0};      ///< RMSE per-step translation error, in meters.
  double mean_rotation_error_deg{0.0};     ///< Mean per-step rotation error, in degrees.
};

/// @brief Compare consecutive-frame relative motion between an estimated and a
/// ground-truth trajectory. Both must already be expressed in the same frame and
/// have equal length; use the shorter length's worth of poses from the front of each
/// if they differ.
TrajectoryError evaluateRelativePoseError(const std::vector<Sophus::SE3d>& estimated,
                                          const std::vector<Sophus::SE3d>& ground_truth);

}  // namespace slam_stack::evaluation
