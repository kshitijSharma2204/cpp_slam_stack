#include <gtest/gtest.h>

#include <Eigen/Geometry>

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
