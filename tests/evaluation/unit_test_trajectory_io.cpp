#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <filesystem>
#include <fstream>

#include "evaluation/TrajectoryIO.hpp"

namespace fs = std::filesystem;

// -------------------- TrajectoryIO --------------------

TEST(TrajectoryIO, LoadMissingFileReturnsNullopt) {
  auto result = slam_stack::evaluation::loadKittiPoses("/does/not/exist.txt");
  EXPECT_FALSE(result.has_value());
}

TEST(TrajectoryIO, LoadMalformedLineReturnsNullopt) {
  const fs::path path = fs::temp_directory_path() / "slam_stack_bad_poses.txt";
  {
    std::ofstream out(path);
    out << "1 2 3\n";  // only 3 numbers, not the required 12
  }

  auto result = slam_stack::evaluation::loadKittiPoses(path);
  EXPECT_FALSE(result.has_value());
}

TEST(TrajectoryIO, WriteThenLoadRoundTripsPoses) {
  const fs::path path = fs::temp_directory_path() / "slam_stack_roundtrip_poses.txt";

  Eigen::AngleAxisd rotation(0.3, Eigen::Vector3d::UnitY());
  Sophus::SE3d pose_a;
  Sophus::SE3d pose_b(rotation.toRotationMatrix(), Eigen::Vector3d(1.0, -2.0, 3.5));
  std::vector<Sophus::SE3d> written{pose_a, pose_b};

  slam_stack::evaluation::writeKittiPoses(written, path);
  auto loaded = slam_stack::evaluation::loadKittiPoses(path);

  ASSERT_TRUE(loaded.has_value());
  ASSERT_EQ(loaded->size(), 2u);
  EXPECT_TRUE((*loaded)[0].matrix().isApprox(pose_a.matrix(), 1e-6));
  EXPECT_TRUE((*loaded)[1].matrix().isApprox(pose_b.matrix(), 1e-6));
}
