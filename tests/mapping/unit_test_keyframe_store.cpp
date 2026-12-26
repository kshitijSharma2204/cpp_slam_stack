#include <gtest/gtest.h>

#include <vector>

#include "mapping/KeyframeStore.hpp"

using slam_stack::mapping::KeyframeParams;
using slam_stack::mapping::KeyframeStore;

namespace {

Sophus::SE3d poseAt(double x, double yaw = 0.0) {
  return {Sophus::SO3d::rotZ(yaw), Eigen::Vector3d(x, 0.0, 0.0)};
}

}  // namespace

TEST(KeyframeStore, SelectsFirstPoseThenEveryThresholdDistance) {
  KeyframeStore store(KeyframeParams{3.0, 15.0, 1.0f});

  for (int i = 0; i <= 10; ++i) {
    store.maybeAdd(static_cast<std::size_t>(i), poseAt(i), {});
  }

  ASSERT_EQ(store.keyframes().size(), 4u);  // x = 0, 3, 6, 9
  EXPECT_EQ(store.keyframes()[1].trajectory_index, 3u);
  EXPECT_EQ(store.keyframes()[3].trajectory_index, 9u);
}

TEST(KeyframeStore, SelectsOnRotationWithoutTranslation) {
  KeyframeStore store(KeyframeParams{3.0, 15.0, 1.0f});

  EXPECT_TRUE(store.maybeAdd(0, poseAt(0.0), {}));
  EXPECT_FALSE(store.maybeAdd(1, poseAt(0.0, 0.1), {}));  // 5.7 deg
  EXPECT_TRUE(store.maybeAdd(2, poseAt(0.0, 0.3), {}));   // 17.2 deg
}

TEST(KeyframeStore, StoresPointsInSensorFrameAndThinned) {
  KeyframeStore store(KeyframeParams{3.0, 15.0, 1.0f});
  const std::vector<slam_stack::data_types::PointXYZ_I> world{{12.2f, 0.2f, 0.2f, 0.5f},
                                                              {12.4f, 0.4f, 0.4f, 0.5f}};

  store.maybeAdd(0, poseAt(10.0), world);

  const auto& points = store.keyframes().front().points;
  ASSERT_EQ(points.size(), 1u);  // Both share one 1 m voxel.
  EXPECT_NEAR(points[0].x, 2.2, 1e-5);
}
