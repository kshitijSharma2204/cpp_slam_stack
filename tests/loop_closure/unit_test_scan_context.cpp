#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include "loop_closure/ScanContext.hpp"

namespace {

using Points = std::vector<slam_stack::data_types::PointXYZ_I>;

Points makeScene(unsigned int seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> xy(-60.0f, 60.0f);
  std::uniform_real_distribution<float> z(-1.5f, 8.0f);
  Points points;
  for (int i = 0; i < 800; ++i) {
    points.push_back({xy(rng), xy(rng), z(rng), 0.0f});
  }
  return points;
}

Points rotated(const Points& points, double yaw) {
  const auto c = static_cast<float>(std::cos(yaw));
  const auto s = static_cast<float>(std::sin(yaw));
  Points result;
  for (const auto& p : points) {
    result.push_back({c * p.x - s * p.y, s * p.x + c * p.y, p.z, p.intensity});
  }
  return result;
}

}  // namespace

TEST(ScanContext, RecoversYawOfARotatedScan) {
  const double yaw = 10 * 2.0 * std::numbers::pi / slam_stack::loop_closure::kSectors;
  const auto query = makeScene(1);
  const auto reference = rotated(query, yaw);

  const auto match = slam_stack::loop_closure::matchScanContexts(
      slam_stack::loop_closure::describeScan(reference),
      slam_stack::loop_closure::describeScan(query));

  EXPECT_LT(match.distance, 0.05);
  EXPECT_NEAR(match.yaw_rad, yaw, 1e-9);
}

TEST(ScanContext, DifferentScenesAreFarApart) {
  const auto match = slam_stack::loop_closure::matchScanContexts(
      slam_stack::loop_closure::describeScan(makeScene(1)),
      slam_stack::loop_closure::describeScan(makeScene(2)));

  EXPECT_GT(match.distance, 0.3);
}

TEST(ScanContext, EmptyScanNeverMatches) {
  const auto empty = slam_stack::loop_closure::describeScan({});

  EXPECT_DOUBLE_EQ(slam_stack::loop_closure::matchScanContexts(empty, empty).distance, 1.0);
}
