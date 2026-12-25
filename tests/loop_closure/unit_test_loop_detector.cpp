#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include "loop_closure/LoopDetector.hpp"
#include "loop_closure/SlamBackEnd.hpp"
#include "odometry/Registration.hpp"

using slam_stack::loop_closure::LoopDetectorParams;
using slam_stack::mapping::Keyframe;

namespace {

using Points = std::vector<slam_stack::data_types::PointXYZ_I>;
constexpr int kPerLap = 25;
constexpr double kCircleRadius = 40.0;

// Vertical poles of random height at random places: a distinctive, unambiguous world.
Points makeWorld() {
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> xy(-90.0f, 90.0f);
  std::uniform_real_distribution<float> height(1.0f, 8.0f);
  Points world;
  for (int pole = 0; pole < 700; ++pole) {
    const float x = xy(rng);
    const float y = xy(rng);
    const float top = height(rng);
    for (float z = -1.5f; z < top; z += 1.0f) {
      world.push_back({x, y, z, 0.0f});
    }
  }
  return world;
}

struct Drive {
  std::vector<Sophus::SE3d> truth;
  std::vector<Keyframe> keyframes;
};

// Laps of a circle. Lap two is seen facing `second_lap_yaw` away from lap one, and its
// odometry poses are shifted by drift that detection must not rely on.
Drive makeDrive(int laps, double second_lap_yaw) {
  const Points world = makeWorld();
  Drive drive;
  for (int i = 0; i < laps * kPerLap; ++i) {
    const double angle = 2.0 * std::numbers::pi * i / kPerLap;
    const bool second = i >= kPerLap;
    const Sophus::SE3d truth(
        Sophus::SO3d::rotZ(angle + (second ? second_lap_yaw : 0.0)),
        Eigen::Vector3d(kCircleRadius * std::cos(angle) + (second ? 1.0 : 0.0),
                        kCircleRadius * std::sin(angle), 0.0));
    Points visible;
    for (const auto& p : slam_stack::odometry::transformPoints(world, truth.inverse())) {
      if (std::hypot(p.x, p.y) < 40.0f) {
        visible.push_back(p);
      }
    }
    const Sophus::SE3d drift = second ? Sophus::SE3d::trans(12.0, -7.0, 2.0) : Sophus::SE3d();
    drive.truth.push_back(truth);
    drive.keyframes.push_back(Keyframe{static_cast<std::size_t>(i), drift * truth, visible});
  }
  return drive;
}

void expectLoopsMatchTruth(const Drive& drive) {
  const auto loops = slam_stack::loop_closure::detectLoops(drive.keyframes);

  EXPECT_GE(loops.size(), 20u);
  for (const auto& loop : loops) {
    const Sophus::SE3d expected = drive.truth[loop.from].inverse() * drive.truth[loop.to];
    EXPECT_LT((expected.inverse() * loop.from_T_to).log().norm(), 0.05)
        << loop.from << " -> " << loop.to;
  }
}

}  // namespace

TEST(LoopDetector, FindsRevisitsDespiteDrift) { expectLoopsMatchTruth(makeDrive(2, 0.0)); }

TEST(LoopDetector, FindsRevisitsDrivenInTheOppositeDirection) {
  expectLoopsMatchTruth(makeDrive(2, std::numbers::pi));
}

TEST(LoopDetector, ReportsNothingWithoutRevisits) {
  EXPECT_TRUE(slam_stack::loop_closure::detectLoops(makeDrive(1, 0.0).keyframes).empty());
  EXPECT_TRUE(slam_stack::loop_closure::detectLoops({}).empty());
}

TEST(SlamBackEnd, RemovesGradualDriftAtRevisits) {
  Drive drive = makeDrive(2, 0.0);
  Sophus::Vector6d bias;
  bias << 0.1, 0.0, 0.02, 0.0, 0.0, 0.003;
  std::vector<Sophus::SE3d> odometry{drive.truth.front()};
  for (std::size_t i = 1; i < drive.truth.size(); ++i) {
    odometry.push_back(odometry.back() * drive.truth[i - 1].inverse() * drive.truth[i] *
                       Sophus::SE3d::exp(bias));
  }
  for (std::size_t i = 0; i < odometry.size(); ++i) {
    drive.keyframes[i].pose = odometry[i];
  }
  const auto revisit_error = [&](const std::vector<Sophus::SE3d>& poses) {
    const std::size_t last = poses.size() - 1;
    const std::size_t first = last - kPerLap;
    return ((drive.truth[first].inverse() * drive.truth[last]).inverse() * poses[first].inverse() *
            poses[last])
        .translation()
        .norm();
  };

  const auto result = slam_stack::loop_closure::closeLoops(odometry, drive.keyframes);

  ASSERT_TRUE(result.has_value());
  EXPECT_GE(result->loops.size(), 20u);
  EXPECT_GT(revisit_error(odometry), 1.0);
  EXPECT_LT(revisit_error(result->trajectory), 0.2);
}

TEST(SlamBackEnd, FailsWithoutKeyframes) {
  EXPECT_FALSE(slam_stack::loop_closure::closeLoops({}, {}).has_value());
}
