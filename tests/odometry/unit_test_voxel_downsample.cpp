#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "kitti/DataTypes.hpp"
#include "odometry/VoxelDownsample.hpp"

static bool pointsNear(const slam_stack::data_types::PointXYZ_I& a,
                       const slam_stack::data_types::PointXYZ_I& b, float tol) {
  return std::abs(a.x - b.x) < tol && std::abs(a.y - b.y) < tol &&
         std::abs(a.z - b.z) < tol && std::abs(a.intensity - b.intensity) < tol;
}

static bool containsPointNear(
    const std::vector<slam_stack::data_types::PointXYZ_I>& points,
    const slam_stack::data_types::PointXYZ_I& expected, float tol = 1e-3f) {
  return std::any_of(points.begin(), points.end(),
                     [&](const auto& p) { return pointsNear(p, expected, tol); });
}

// -------------------- VoxelDownsample --------------------

TEST(VoxelDownsample, EmptyInputReturnsEmpty) {
  slam_stack::odometry::VoxelDownsample downsampler(1.0f);

  auto result = downsampler.downsample({});

  EXPECT_TRUE(result.empty());
}

TEST(VoxelDownsample, ReturnsSamePointWhenAloneInVoxel) {
  slam_stack::odometry::VoxelDownsample downsampler(1.0f);
  const slam_stack::data_types::PointXYZ_I point{5.0f, 5.0f, 5.0f, 0.5f};

  auto result = downsampler.downsample({point});

  ASSERT_EQ(result.size(), 1u);
  EXPECT_TRUE(containsPointNear(result, point));
}

TEST(VoxelDownsample, KeepsFirstPointInsertedPerVoxel) {
  slam_stack::odometry::VoxelDownsample downsampler(1.0f);
  // All three land in voxel {0,0,0} at voxel_size 1.0. Per the paper, the first point
  // inserted survives - no averaging - so the second and third points are dropped.
  const std::vector<slam_stack::data_types::PointXYZ_I> points{
      {0.1f, 0.1f, 0.1f, 0.2f},
      {0.3f, 0.1f, 0.1f, 0.4f},
      {0.2f, 0.1f, 0.1f, 0.6f},
  };

  auto result = downsampler.downsample(points);

  ASSERT_EQ(result.size(), 1u);
  EXPECT_TRUE(containsPointNear(result, points[0]));
}

TEST(VoxelDownsample, KeepsPointsInDifferentVoxelsSeparate) {
  slam_stack::odometry::VoxelDownsample downsampler(1.0f);
  const slam_stack::data_types::PointXYZ_I near_origin{0.1f, 0.1f, 0.1f, 0.5f};
  const slam_stack::data_types::PointXYZ_I far_away{5.1f, 5.1f, 5.1f, 0.5f};

  auto result = downsampler.downsample({near_origin, far_away});

  ASSERT_EQ(result.size(), 2u);
  EXPECT_TRUE(containsPointNear(result, near_origin));
  EXPECT_TRUE(containsPointNear(result, far_away));
}

TEST(VoxelDownsample, CoarserResolutionProducesFewerOrEqualPoints) {
  // Same input, two voxel sizes derived from one base size v via the paper's alpha/beta
  // scales: alpha*v for map insertion (finer), beta*v for the registration source
  // (coarser) - the coarser pass should never keep more points than the finer one.
  const float base_voxel_size = 1.0f;
  slam_stack::odometry::VoxelDownsample map_downsampler(
      slam_stack::odometry::kMapVoxelScale * base_voxel_size);
  slam_stack::odometry::VoxelDownsample registration_downsampler(
      slam_stack::odometry::kRegistrationVoxelScale * base_voxel_size);

  std::vector<slam_stack::data_types::PointXYZ_I> points;
  for (int i = 0; i < 10; ++i) {
    points.push_back({0.1f * static_cast<float>(i), 0.0f, 0.0f, 0.5f});
  }

  auto map_result = map_downsampler.downsample(points);
  auto registration_result = registration_downsampler.downsample(points);

  EXPECT_LE(registration_result.size(), map_result.size());
}
