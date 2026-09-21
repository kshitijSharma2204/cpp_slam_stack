#include <gtest/gtest.h>

#include <limits>

#include "kitti/DataTypes.hpp"
#include "odometry/VoxelMap.hpp"

static void expectPointEqual(const slam_stack::data_types::PointXYZ_I& actual,
                             const slam_stack::data_types::PointXYZ_I& expected) {
  EXPECT_FLOAT_EQ(actual.x, expected.x);
  EXPECT_FLOAT_EQ(actual.y, expected.y);
  EXPECT_FLOAT_EQ(actual.z, expected.z);
  EXPECT_FLOAT_EQ(actual.intensity, expected.intensity);
}

// -------------------- VoxelMap --------------------

TEST(VoxelMap, NearestNeighborOnEmptyMapReturnsNullopt) {
  slam_stack::odometry::VoxelMap map(1.0f);

  auto result = map.getNearestNeighbor(slam_stack::data_types::PointXYZ_I{0.0f, 0.0f, 0.0f, 0.0f});

  EXPECT_FALSE(result.has_value());
}

TEST(VoxelMap, NearestNeighborFindsExactMatch) {
  slam_stack::odometry::VoxelMap map(1.0f);
  const slam_stack::data_types::PointXYZ_I inserted{5.0f, 5.0f, 5.0f, 0.5f};
  map.insert({inserted});

  auto result = map.getNearestNeighbor(inserted);

  ASSERT_TRUE(result.has_value());
  expectPointEqual(*result, inserted);
}

TEST(VoxelMap, NearestNeighborFindsClosestAmongMultipleCandidates) {
  slam_stack::odometry::VoxelMap map(1.0f);
  // Both land in the same voxel {0,0,0} as the query, at 1.0 voxel size.
  const slam_stack::data_types::PointXYZ_I closer{0.1f, 0.0f, 0.0f, 0.5f};
  const slam_stack::data_types::PointXYZ_I farther{0.5f, 0.0f, 0.0f, 0.5f};
  map.insert({farther, closer});

  auto result = map.getNearestNeighbor(slam_stack::data_types::PointXYZ_I{0.0f, 0.0f, 0.0f, 0.0f});

  ASSERT_TRUE(result.has_value());
  expectPointEqual(*result, closer);
}

TEST(VoxelMap, NearestNeighborSearchesAdjacentVoxel) {
  slam_stack::odometry::VoxelMap map(1.0f);
  // query's own voxel is {0,0,0} (floor(0.9) == 0); this point's voxel is {1,1,1}
  // (floor(1.1) == 1) - a corner-adjacent neighbor, not the same voxel.
  const slam_stack::data_types::PointXYZ_I neighbor{1.1f, 1.1f, 1.1f, 0.5f};
  map.insert({neighbor});

  auto result = map.getNearestNeighbor(
      slam_stack::data_types::PointXYZ_I{0.9f, 0.9f, 0.9f, 0.0f});

  ASSERT_TRUE(result.has_value());
  expectPointEqual(*result, neighbor);
}

TEST(VoxelMap, NearestNeighborReturnsNulloptWhenOutsideSearchRadius) {
  slam_stack::odometry::VoxelMap map(1.0f);
  // Voxel {5,5,5} is far outside the 3x3x3 block around the query's voxel {0,0,0}.
  const slam_stack::data_types::PointXYZ_I far_away{5.5f, 5.5f, 5.5f, 0.5f};
  map.insert({far_away});

  auto result = map.getNearestNeighbor(slam_stack::data_types::PointXYZ_I{0.0f, 0.0f, 0.0f, 0.0f});

  EXPECT_FALSE(result.has_value());
}

TEST(VoxelMap, RespectsMaxPointsPerVoxelCap) {
  // Cap of 1: only the first point inserted into a voxel is kept.
  slam_stack::odometry::VoxelMap map(1.0f, std::numeric_limits<float>::max(), 1);
  const slam_stack::data_types::PointXYZ_I first{0.1f, 0.1f, 0.1f, 0.5f};
  const slam_stack::data_types::PointXYZ_I second{0.9f, 0.9f, 0.9f, 0.5f};  // same voxel {0,0,0}

  map.insert({first});
  map.insert({second});  // voxel already has 1 point - dropped

  // Query right at the dropped point's location; if the cap worked, the only
  // candidate the map actually knows about is "first", not "second".
  auto result = map.getNearestNeighbor(second);

  ASSERT_TRUE(result.has_value());
  expectPointEqual(*result, first);
}

TEST(VoxelMap, RemoveFarVoxelsPrunesDistantVoxels) {
  slam_stack::odometry::VoxelMap map(1.0f, /*max_range=*/10.0f);
  const slam_stack::data_types::PointXYZ_I far_point{100.0f, 0.0f, 0.0f, 0.5f};
  map.insert({far_point});

  map.removeFarVoxels(slam_stack::data_types::PointXYZ_I{0.0f, 0.0f, 0.0f, 0.0f});

  auto result = map.getNearestNeighbor(far_point);
  EXPECT_FALSE(result.has_value());
}

TEST(VoxelMap, RemoveFarVoxelsKeepsNearbyVoxels) {
  slam_stack::odometry::VoxelMap map(1.0f, /*max_range=*/10.0f);
  const slam_stack::data_types::PointXYZ_I near_point{2.0f, 0.0f, 0.0f, 0.5f};
  map.insert({near_point});

  map.removeFarVoxels(slam_stack::data_types::PointXYZ_I{0.0f, 0.0f, 0.0f, 0.0f});

  auto result = map.getNearestNeighbor(near_point);
  ASSERT_TRUE(result.has_value());
  expectPointEqual(*result, near_point);
}
