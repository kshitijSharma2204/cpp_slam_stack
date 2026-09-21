#include <gtest/gtest.h>

#include "odometry/AdaptiveThreshold.hpp"

// -------------------- AdaptiveThreshold --------------------

TEST(AdaptiveThreshold, GetThresholdBeforeAnyUpdateReturnsMinThreshold) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.5f);

  EXPECT_FLOAT_EQ(threshold.getThreshold(), 0.5f);
}

TEST(AdaptiveThreshold, UpdateBelowMinThresholdIsIgnored) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.5f);

  threshold.update(0.3f);  // 0.3 < min_threshold (0.5) - filtered out, per delta_min in the paper

  EXPECT_FLOAT_EQ(threshold.getThreshold(), 0.5f);
}

TEST(AdaptiveThreshold, UpdateAboveMinThresholdIsAccumulated) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.1f);

  threshold.update(1.0f);  // sum_squared = 1.0, count = 1 -> rms = 1.0 -> threshold = 3 * 1.0

  EXPECT_NEAR(threshold.getThreshold(), 3.0f, 1e-4f);
}

TEST(AdaptiveThreshold, MultipleUpdatesProduceRunningRms) {
  slam_stack::odometry::AdaptiveThreshold threshold(0.1f);

  threshold.update(1.0f);  // sum_squared = 1.0
  threshold.update(2.0f);  // sum_squared = 1.0 + 4.0 = 5.0, count = 2

  // rms = sqrt(5.0 / 2) = sqrt(2.5) ~= 1.5811388, threshold = 3 * rms ~= 4.7434165
  EXPECT_NEAR(threshold.getThreshold(), 4.7434165f, 1e-3f);
}
