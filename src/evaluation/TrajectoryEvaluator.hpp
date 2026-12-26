/**
 * @file TrajectoryEvaluator.hpp
 * @author Kshitij Sharma
 * @brief Compares an estimated trajectory against ground truth via relative pose
 * error (RPE), KITTI segment drift, and absolute trajectory error (ATE). None of them
 * is biased by a constant world-frame offset between the two trajectories.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>
#include <sophus/se3.hpp>
#include <vector>

namespace slam_stack::evaluation {

/// @brief Aggregated relative pose error over a trajectory pair.
struct TrajectoryError {
  double mean_translation_error{0.0};      ///< Mean per-step translation error, in meters.
  double rmse_translation_error{0.0};      ///< RMSE per-step translation error, in meters.
  double mean_rotation_error_deg{0.0};     ///< Mean per-step rotation error, in degrees.
};

/// @brief Compares consecutive-frame motion between the two trajectories, which must
/// already share a frame; if their lengths differ, only the shorter one is used.
TrajectoryError evaluateRelativePoseError(const std::vector<Sophus::SE3d>& estimated,
                                          const std::vector<Sophus::SE3d>& ground_truth);

/// @brief KITTI odometry benchmark drift: relative error over 100..800 m segments,
/// normalized by segment length. Exposes accumulated drift that per-step RPE hides.
struct SegmentError {
  double translation_percent{0.0};       ///< Mean translation drift, in % of distance.
  double rotation_deg_per_100m{0.0};     ///< Mean rotation drift, in degrees per 100 m.
  std::size_t segment_count{0};          ///< Segments averaged; 0 if the drive is too short.
};

/// @brief Segment drift, sampled as the KITTI devkit does (every 10th start frame).
SegmentError evaluateSegmentError(const std::vector<Sophus::SE3d>& estimated,
                                  const std::vector<Sophus::SE3d>& ground_truth);

/// @brief ATE: position RMSE in meters after the best rigid (no scale) alignment of the
/// estimate onto ground truth. Returns 0 for fewer than 3 poses.
double evaluateAbsoluteTrajectoryError(const std::vector<Sophus::SE3d>& estimated,
                                       const std::vector<Sophus::SE3d>& ground_truth);

}  // namespace slam_stack::evaluation
