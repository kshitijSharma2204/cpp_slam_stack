#include <gtest/gtest.h>

#include <vector>

#include "mapping/MapMorph.hpp"

using slam_stack::data_types::PointXYZ_I;
using slam_stack::mapping::buildMapMorph;

namespace {
const auto kKeepAll = [](const PointXYZ_I&, std::size_t) { return true; };
}

TEST(MapMorph, EachPointMovesWithItsOwnScan) {
  const std::vector<std::vector<PointXYZ_I>> updates{{{5.0f, 0.0f, 0.0f, 0.0f}},
                                                     {{20.0f, 0.0f, 0.0f, 0.0f}}};
  const std::vector<Sophus::SE3d> original{Sophus::SE3d(), Sophus::SE3d::transX(10.0)};
  const std::vector<Sophus::SE3d> corrected{Sophus::SE3d(),
                                            Sophus::SE3d::transY(3.0) * original[1]};

  const auto morph = buildMapMorph(updates, original, corrected, 0.5f, 100, kKeepAll);

  ASSERT_EQ(morph.start.size(), 2u);
  EXPECT_EQ(morph.scan_end, (std::vector<std::size_t>{1, 2}));
  EXPECT_TRUE(morph.end[0].isApprox(Eigen::Vector3d(5.0, 0.0, 0.0)));
  EXPECT_TRUE(morph.start[1].isApprox(Eigen::Vector3d(20.0, 0.0, 0.0)));
  EXPECT_TRUE(morph.end[1].isApprox(Eigen::Vector3d(20.0, 3.0, 0.0)));
}

TEST(MapMorph, ThinsFiltersAndRespectsPointLimit) {
  std::vector<PointXYZ_I> line;
  for (int i = 0; i < 1000; ++i) {
    line.push_back({0.1f * static_cast<float>(i), 0.0f, 0.0f, 0.0f});
  }
  const std::vector<Sophus::SE3d> poses(1);

  const auto thinned = buildMapMorph({line}, poses, poses, 1.0f, 1000, kKeepAll);
  const auto limited = buildMapMorph({line}, poses, poses, 1.0f, 30, kKeepAll);
  const auto filtered = buildMapMorph({line}, poses, poses, 1.0f, 1000,
                                      [](const PointXYZ_I& p, std::size_t) { return p.x < 10.0f; });

  EXPECT_NEAR(static_cast<double>(thinned.start.size()), 100.0, 1.0);
  EXPECT_LE(limited.start.size(), 30u);
  EXPECT_GT(limited.start.size(), 15u);
  EXPECT_NEAR(static_cast<double>(filtered.start.size()), 10.0, 1.0);
}

TEST(MapMorph, MismatchedInputGivesEmptyMorph) {
  EXPECT_TRUE(buildMapMorph({{}}, {}, {}, 1.0f, 10, kKeepAll).start.empty());
}

TEST(MapMorph, InterpolationHitsBothEndsAndTheMiddle) {
  const std::vector<Eigen::Vector3d> start{{0.0, 0.0, 0.0}};
  const std::vector<Eigen::Vector3d> end{{2.0, 4.0, 6.0}};
  std::vector<Eigen::Vector3d> out;

  slam_stack::mapping::interpolate(start, end, 0.0, out);
  EXPECT_EQ(out[0], start[0]);
  slam_stack::mapping::interpolate(start, end, 1.0, out);
  EXPECT_EQ(out[0], end[0]);
  slam_stack::mapping::interpolate(start, end, 0.5, out);
  EXPECT_TRUE(out[0].isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));
}

TEST(MapMorph, SmoothStepIsClampedAndSymmetric) {
  EXPECT_DOUBLE_EQ(slam_stack::mapping::smoothStep(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(slam_stack::mapping::smoothStep(0.5), 0.5);
  EXPECT_DOUBLE_EQ(slam_stack::mapping::smoothStep(2.0), 1.0);
}
