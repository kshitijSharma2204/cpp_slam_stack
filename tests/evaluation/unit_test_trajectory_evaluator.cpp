#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <vector>

#include "evaluation/TrajectoryEvaluator.hpp"

// -------------------- TrajectoryEvaluator --------------------

TEST(TrajectoryEvaluator, FewerThanTwoPosesReturnsZeroError) {
  std::vector<Sophus::SE3d> one_pose{Sophus::SE3d()};

  auto error = slam_stack::evaluation::evaluateRelativePoseError(one_pose, one_pose);

  EXPECT_DOUBLE_EQ(error.mean_translation_error, 0.0);
  EXPECT_DOUBLE_EQ(error.rmse_translation_error, 0.0);
  EXPECT_DOUBLE_EQ(error.mean_rotation_error_deg, 0.0);
}

TEST(TrajectoryEvaluator, IdenticalTrajectoriesHaveZeroError) {
  std::vector<Sophus::SE3d> trajectory{
      Sophus::SE3d(), Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0)),
      Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(2.0, 0.0, 0.0))};

  auto error = slam_stack::evaluation::evaluateRelativePoseError(trajectory, trajectory);

  EXPECT_NEAR(error.mean_translation_error, 0.0, 1e-9);
  EXPECT_NEAR(error.rmse_translation_error, 0.0, 1e-9);
  EXPECT_NEAR(error.mean_rotation_error_deg, 0.0, 1e-9);
}

TEST(TrajectoryEvaluator, ConstantFrameOffsetOnBothTrajectoriesCancelsOut) {
  std::vector<Sophus::SE3d> trajectory{
      Sophus::SE3d(), Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0)),
      Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(2.0, 0.5, 0.0))};

  // A fixed extrinsic applied to every pose in one trajectory (as happens when
  // comparing across the velodyne/camera frames) must not introduce any relative
  // pose error, since relative motion is invariant to a constant left-multiplied offset.
  Eigen::AngleAxisd extrinsic_rotation(0.7, Eigen::Vector3d::UnitZ());
  Sophus::SE3d frame_offset(extrinsic_rotation.toRotationMatrix(), Eigen::Vector3d(5.0, -1.0, 2.0));

  std::vector<Sophus::SE3d> offset_trajectory;
  offset_trajectory.reserve(trajectory.size());
  for (const auto& pose : trajectory) {
    offset_trajectory.push_back(frame_offset * pose);
  }

  auto error = slam_stack::evaluation::evaluateRelativePoseError(trajectory, offset_trajectory);

  EXPECT_NEAR(error.mean_translation_error, 0.0, 1e-9);
  EXPECT_NEAR(error.mean_rotation_error_deg, 0.0, 1e-9);
}

TEST(TrajectoryEvaluator, DetectsKnownTranslationError) {
  std::vector<Sophus::SE3d> ground_truth{
      Sophus::SE3d(), Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0))};
  std::vector<Sophus::SE3d> estimated{
      Sophus::SE3d(), Sophus::SE3d(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.1, 0.0, 0.0))};

  auto error = slam_stack::evaluation::evaluateRelativePoseError(estimated, ground_truth);

  EXPECT_NEAR(error.mean_translation_error, 0.1, 1e-9);
}

namespace {

// Straight drive along x, one pose per meter, with x scaled by `scale`.
std::vector<Sophus::SE3d> makeStraightDrive(int poses, double scale) {
  std::vector<Sophus::SE3d> trajectory;
  for (int i = 0; i < poses; ++i) {
    trajectory.emplace_back(Eigen::Matrix3d::Identity(), Eigen::Vector3d(scale * i, 0.0, 0.0));
  }
  return trajectory;
}

}  // namespace

TEST(TrajectoryEvaluator, SegmentErrorReportsKnownScaleDriftAsPercent) {
  const auto ground_truth = makeStraightDrive(1000, 1.0);
  const auto estimated = makeStraightDrive(1000, 1.01);

  const auto error = slam_stack::evaluation::evaluateSegmentError(estimated, ground_truth);

  EXPECT_GT(error.segment_count, 0u);
  // Segments end on the first pose past the nominal length, hence the small tolerance.
  EXPECT_NEAR(error.translation_percent, 1.0, 0.02);
  EXPECT_NEAR(error.rotation_deg_per_100m, 0.0, 1e-9);
}

TEST(TrajectoryEvaluator, SegmentErrorHasNoSegmentsOnShortDrive) {
  const auto drive = makeStraightDrive(50, 1.0);

  const auto error = slam_stack::evaluation::evaluateSegmentError(drive, drive);

  EXPECT_EQ(error.segment_count, 0u);
  EXPECT_DOUBLE_EQ(error.translation_percent, 0.0);
}

TEST(TrajectoryEvaluator, AbsoluteErrorIgnoresRigidOffsetButNotDrift) {
  std::vector<Sophus::SE3d> ground_truth;
  for (int i = 0; i < 100; ++i) {
    ground_truth.emplace_back(Eigen::Matrix3d::Identity(),
                              Eigen::Vector3d(i, 10.0 * std::sin(0.1 * i), 0.1 * i));
  }
  const Sophus::SE3d offset(
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
      Eigen::Vector3d(5.0, -1.0, 2.0));
  std::vector<Sophus::SE3d> moved;
  for (const auto& pose : ground_truth) {
    moved.push_back(offset * pose);
  }

  EXPECT_NEAR(slam_stack::evaluation::evaluateAbsoluteTrajectoryError(moved, ground_truth), 0.0,
              1e-9);

  // Alternating +-1 m vertical error cannot be removed by a rigid alignment.
  for (std::size_t i = 0; i < moved.size(); ++i) {
    moved[i].translation().z() += (i % 2 == 0) ? 1.0 : -1.0;
  }
  EXPECT_NEAR(slam_stack::evaluation::evaluateAbsoluteTrajectoryError(moved, ground_truth), 1.0,
              0.01);
}
