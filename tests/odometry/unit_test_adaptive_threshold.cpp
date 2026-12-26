#include <gtest/gtest.h>

#include <cmath>

#include "odometry/AdaptiveThreshold.hpp"

// -------------------- AdaptiveThreshold --------------------

TEST(AdaptiveThreshold, StartsAtThreeInitialSigma) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.5f, 2.0f);

  EXPECT_FLOAT_EQ(threshold.getThreshold(), 6.0f);
}

TEST(AdaptiveThreshold, UpdateBelowMinThresholdIsIgnored) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.5f, 2.0f);

  threshold.update(0.3f);  // 0.3 < min_threshold (0.5) - filtered out, per delta_min in the paper

  EXPECT_FLOAT_EQ(threshold.getThreshold(), 6.0f);
}

TEST(AdaptiveThreshold, UpdateAboveMinThresholdIsAccumulated) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.1f, 2.0f);

  threshold.update(1.0f);  // sum_squared = 4 + 1, count = 2

  EXPECT_NEAR(threshold.getThreshold(), 3.0f * std::sqrt(2.5f), 1e-4f);
}

TEST(AdaptiveThreshold, ConvergesTowardObservedDeviations) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.1f, 2.0f);

  for (int i = 0; i < 10000; ++i) {
    threshold.update(0.2f);
  }

  // The loose initial sigma washes out, leaving 3 * the observed deviation.
  EXPECT_NEAR(threshold.getThreshold(), 0.6f, 5e-3f);
}
