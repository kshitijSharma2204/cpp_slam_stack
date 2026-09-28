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

/// @brief KISS-ICP-style adaptive threshold: 3 standard deviations of past model
/// deviations, so the correspondence threshold tightens or loosens with recent motion.
class AdaptiveThreshold {
 public:
  /// @brief Construct with a floor threshold used before any deviation is observed.
  AdaptiveThreshold(float min_threshold);

  AdaptiveThreshold(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold& operator=(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold(AdaptiveThreshold&&) = delete;
  AdaptiveThreshold& operator=(AdaptiveThreshold&&) = delete;
  ~AdaptiveThreshold() = default;

  /// @brief Current threshold: min_threshold_ until update() has been called once.
  float getThreshold();

  /// @brief Fold in one scan's model deviation, ignored if below min_threshold_.
  void update(float model_deviation);

 private:
  float min_threshold_{0.0};           ///< Floor threshold before any update().
  float sum_squared_deviations_{0.0};  ///< Running sum of squared deviations.
  int count_{0};                       ///< Number of deviations folded into the sum.
};

}  // namespace slam_stack::odometry