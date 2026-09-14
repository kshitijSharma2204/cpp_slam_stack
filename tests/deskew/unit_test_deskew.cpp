#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>

#include "deskew/Deskew.hpp"
#include "kitti/DataTypes.hpp"

static slam_stack::data_types::ScanWindow makeWindow(std::chrono::nanoseconds duration) {
  return slam_stack::data_types::ScanWindow{
      .start = slam_stack::data_types::Timestamp{std::chrono::nanoseconds{0}},
      .trigger = slam_stack::data_types::Timestamp{duration / 2},
      .end = slam_stack::data_types::Timestamp{duration}};
}

static void expectPointNear(const slam_stack::data_types::PointXYZ_I& actual,
                            const slam_stack::data_types::PointXYZ_I& expected, double tol) {
  EXPECT_NEAR(actual.x, expected.x, tol);
  EXPECT_NEAR(actual.y, expected.y, tol);
  EXPECT_NEAR(actual.z, expected.z, tol);
}

// -------------------- Deskew --------------------

// Forward velocity only, one point with a known negative dt_i (captured before trigger).
// Hand-computed expected output, matches the worked example: vf=10, dt_i=-0.03s,
// raw (20.0, 1.5, -1.0) -> expected (19.7, 1.5, -1.0).
TEST(Deskew, PureTranslation) {
  // 100ms window, 6 points -> index 1 lands at t_i = 20ms; trigger is the midpoint (50ms),
  // so dt_i = 20ms - 50ms = -30ms = -0.03s, matching the worked example exactly.
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[1] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[1], slam_stack::data_types::PointXYZ_I{19.7f, 1.5f, -1.0f, 0.5f},
                  1e-3);
}

// All OxtsFrame velocity/angular-rate fields zero => xi is zero for every point =>
// exp(xi) is identity => every output point must equal its input exactly.
TEST(Deskew, ZeroVelocityIsNoOp) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[1] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{.points = points,
                                         .window = makeWindow(std::chrono::milliseconds(100)),
                                         .oxts = slam_stack::data_types::OxtsFrame{.t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[1], slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f},
                  1e-3);
}

// With nonzero forward velocity, a point captured before trigger (negative dt) and one
// captured after (positive dt) must be corrected in opposite directions.
TEST(Deskew, CorrectionSignFlipsAcrossTrigger) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[1] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};
  points[4] = slam_stack::data_types::PointXYZ_I{100.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[1], slam_stack::data_types::PointXYZ_I{19.7f, 1.5f, -1.0f, 0.5f},
                  1e-3);
  expectPointNear(scan.points[4], slam_stack::data_types::PointXYZ_I{100.3f, 1.5f, -1.0f, 0.5f},
                  1e-3);
}

// Zero linear velocity, nonzero angular rate only: point should rotate but not translate.
// Rotation is length-preserving, so instead of hand-deriving Rodrigues' formula, check the
// invariant: the point's distance from the origin is unchanged, but its position moved.
TEST(Deskew, RotationOnly) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  const slam_stack::data_types::PointXYZ_I raw{20.0f, 1.5f, -1.0f, 0.5f};
  points[1] = raw;

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.wf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  const auto& corrected = scan.points[1];
  const double raw_norm = std::sqrt(raw.x * raw.x + raw.y * raw.y + raw.z * raw.z);
  const double corrected_norm =
      std::sqrt(corrected.x * corrected.x + corrected.y * corrected.y + corrected.z * corrected.z);

  EXPECT_NEAR(corrected_norm, raw_norm, 1e-3);
  const double moved =
      std::abs(corrected.x - raw.x) + std::abs(corrected.y - raw.y) + std::abs(corrected.z - raw.z);
  EXPECT_GT(moved, 1e-3);
}

// index=0 and index=num_points-1 hit the interpolation ratio's exact extremes (0.0 and 1.0),
// so dt_i simplifies to exactly (start - trigger) and (end - trigger): +-50ms here, giving
// exact, hand-computable corrections of -0.5 and +0.5.
TEST(Deskew, FirstAndLastPointBoundaries) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[0] = slam_stack::data_types::PointXYZ_I{10.0f, 0.0f, 0.0f, 0.5f};
  points[5] = slam_stack::data_types::PointXYZ_I{10.0f, 0.0f, 0.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[0], slam_stack::data_types::PointXYZ_I{9.5f, 0.0f, 0.0f, 0.5f}, 1e-3);
  expectPointNear(scan.points[5], slam_stack::data_types::PointXYZ_I{10.5f, 0.0f, 0.0f, 0.5f},
                  1e-3);
}

// With 5 points (num_points - 1 == 4), index 2 gives ratio 2/4 = 0.5, landing exactly on
// window.trigger - so dt_i is exactly zero and the correction must be exactly zero too,
// regardless of velocity.
TEST(Deskew, PointNearTriggerHasNearZeroCorrection) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(5);
  points[2] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[2], slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f},
                  1e-3);
}

// num_points == 1 makes getInterpolatedPointTimestamp divide by (num_points - 1) == 0,
// giving ratio 0.0/0.0 = NaN. Documents current behavior rather than asserting a specific
// (nonexistent) correct value.
TEST(Deskew, SinglePointScanEdgeCase) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(1);
  points[0] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  expectPointNear(scan.points[0], slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f},
                  1e-3);
}

// deskew() must only ever modify x, y, z - intensity must survive unchanged.
TEST(Deskew, IntensityUnchanged) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[1] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  slam_stack::data_types::LidarScan scan{
      .points = points,
      .window = makeWindow(std::chrono::milliseconds(100)),
      .oxts = slam_stack::data_types::OxtsFrame{.vf = 10.0, .wf = 5.0, .t = {}}};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  EXPECT_FLOAT_EQ(scan.points[1].intensity, 0.5f);
}

// deskew() takes the scan by reference; window, oxts, and index must remain
// untouched - only points should be mutated.
TEST(Deskew, ScanMetadataUnchanged) {
  std::vector<slam_stack::data_types::PointXYZ_I> points(6);
  points[1] = slam_stack::data_types::PointXYZ_I{20.0f, 1.5f, -1.0f, 0.5f};

  const auto window = makeWindow(std::chrono::milliseconds(100));
  const slam_stack::data_types::OxtsFrame oxts{.vf = 10.0, .t = {}};

  slam_stack::data_types::LidarScan scan{
      .points = points, .index = 42, .window = window, .oxts = oxts};

  slam_stack::deskew::Deskew deskew;
  deskew.deskew(scan);

  EXPECT_EQ(scan.index, 42u);
  EXPECT_EQ(scan.window.start.since_epoch, window.start.since_epoch);
  EXPECT_EQ(scan.window.trigger.since_epoch, window.trigger.since_epoch);
  EXPECT_EQ(scan.window.end.since_epoch, window.end.since_epoch);
  EXPECT_DOUBLE_EQ(scan.oxts.vf, oxts.vf);
}