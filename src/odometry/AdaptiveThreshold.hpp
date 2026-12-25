/**
 * @file AdaptiveThreshold.hpp
 * @author Kshitij Sharma
 * @brief Tracks a running correspondence-distance threshold for ICP registration.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

namespace slam_stack::odometry {

/// @brief Deviation (m) assumed before any motion is observed. Deliberately loose, matching
/// KISS-ICP's default, so the first registrations can recover from a zero-motion guess.
inline constexpr float kInitialSigma = 2.0f;

/// @brief KISS-ICP-style adaptive threshold: 3 standard deviations of past model
/// deviations, so the correspondence threshold tightens or loosens with recent motion.
class AdaptiveThreshold {
 public:
  /// @brief Construct with the smallest deviation worth recording, and the initial sigma,
  /// which counts as one observed sample.
  explicit AdaptiveThreshold(float min_threshold, float initial_sigma = kInitialSigma);

  AdaptiveThreshold(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold& operator=(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold(AdaptiveThreshold&&) = delete;
  AdaptiveThreshold& operator=(AdaptiveThreshold&&) = delete;
  ~AdaptiveThreshold() = default;

  /// @brief Current 3-sigma threshold, used directly as ICP's maximum correspondence
  /// distance; callers must not scale it by 3 again.
  float getThreshold();

  /// @brief Fold in one scan's model deviation, ignored if below min_threshold_.
  void update(float model_deviation);

 private:
  float min_threshold_{0.0};           ///< Deviations at or below this are ignored.
  float sum_squared_deviations_{0.0};  ///< Running sum of squared deviations.
  int count_{0};                       ///< Number of samples in the sum, initial one included.
};

}  // namespace slam_stack::odometry