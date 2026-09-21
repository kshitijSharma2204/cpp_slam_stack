#include <gtest/gtest.h>

#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/Odometry.hpp"

namespace {

// A 3x3x3 grid spaced 2m apart: enough geometric spread in x/y/z to constrain a
// translation-only alignment, and far enough apart (relative to the 0.5m/1.5m
// map/registration voxel sizes below) that downsampling keeps every point distinct.
std::vector<slam_stack::data_types::PointXYZ_I> makeGridCloud() {
  std::vector<slam_stack::data_types::PointXYZ_I> points;
  for (float x : {0.0f, 2.0f, 4.0f}) {
    for (float y : {0.0f, 2.0f, 4.0f}) {
      for (float z : {0.0f, 2.0f, 4.0f}) {
        points.push_back(slam_stack::data_types::PointXYZ_I{x, y, z, 0.0f});
      }
    }
  }
  return points;
}

std::vector<slam_stack::data_types::PointXYZ_I> shiftCloud(
    const std::vector<slam_stack::data_types::PointXYZ_I>& points, float dx, float dy, float dz) {
  std::vector<slam_stack::data_types::PointXYZ_I> shifted;
  shifted.reserve(points.size());
  for (const auto& p : points) {
    shifted.push_back(slam_stack::data_types::PointXYZ_I{p.x + dx, p.y + dy, p.z + dz, p.intensity});
  }
  return shifted;
}

slam_stack::data_types::LidarScan makeScan(std::vector<slam_stack::data_types::PointXYZ_I> points) {
  slam_stack::data_types::LidarScan scan;
  scan.points = std::move(points);
  return scan;
}

}  // namespace

// -------------------- Odometry --------------------

TEST(Odometry, FirstScanYieldsIdentityPose) {
  slam_stack::odometry::Odometry odometry(1.0f, 100.0f, 0.1f);

  odometry.processScan(makeScan(makeGridCloud()));

  const Sophus::SE3d pose = odometry.getCurrentPose();
  EXPECT_TRUE(pose.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-9));
}

TEST(Odometry, RepeatedScanWithNoMotionStaysNearIdentity) {
  slam_stack::odometry::Odometry odometry(1.0f, 100.0f, 0.1f);
  const auto cloud = makeGridCloud();

  odometry.processScan(makeScan(cloud));
  odometry.processScan(makeScan(cloud));

  const Sophus::SE3d pose = odometry.getCurrentPose();
  EXPECT_NEAR(pose.translation().norm(), 0.0, 1e-3);
}

TEST(Odometry, SecondScanRecoversKnownSmallTranslation) {
  slam_stack::odometry::Odometry odometry(1.0f, 100.0f, 0.1f);
  const auto cloud = makeGridCloud();
  const float dx = 0.05f;
  const float dy = 0.03f;
  const float dz = -0.02f;

  // A sensor that truly moves by +d in the world frame sees world-fixed points shift
  // by -d in its own local frame, so the synthetic second scan is shifted by -d.
  odometry.processScan(makeScan(cloud));
  odometry.processScan(makeScan(shiftCloud(cloud, -dx, -dy, -dz)));

  const Eigen::Vector3d translation = odometry.getCurrentPose().translation();
  EXPECT_NEAR(translation.x(), dx, 1e-2);
  EXPECT_NEAR(translation.y(), dy, 1e-2);
  EXPECT_NEAR(translation.z(), dz, 1e-2);
}

TEST(Odometry, ThirdScanContinuesTrackingConstantTranslation) {
  slam_stack::odometry::Odometry odometry(1.0f, 100.0f, 0.1f);
  const auto cloud = makeGridCloud();
  const float dx = 0.05f;

  odometry.processScan(makeScan(cloud));
  odometry.processScan(makeScan(shiftCloud(cloud, -dx, 0.0f, 0.0f)));
  odometry.processScan(makeScan(shiftCloud(cloud, -2 * dx, 0.0f, 0.0f)));

  const Eigen::Vector3d translation = odometry.getCurrentPose().translation();
  EXPECT_NEAR(translation.x(), 2 * dx, 1e-2);
}
