#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

#include "config/ConfigReader.hpp"
#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"

namespace fs = std::filesystem;
using slam_stack::data_loader::DataLoader;
using slam_stack::data_loader::DatasetPaths;

static void writeTextFile(const fs::path& p, const std::string& content) {
  fs::create_directories(p.parent_path());
  std::ofstream out(p);
  ASSERT_TRUE(out.is_open());
  out << content;
}

static void writeKittiBin(const fs::path& p, const std::vector<float>& floats) {
  fs::create_directories(p.parent_path());
  std::ofstream out(p, std::ios::binary);
  ASSERT_TRUE(out.is_open());
  out.write(reinterpret_cast<const char*>(floats.data()),
            static_cast<std::streamsize>(floats.size() * sizeof(float)));
  ASSERT_TRUE(out.good());
}

TEST(ConfigReader, MissingFileReturnsNullopt) {
  auto paths = slam_stack::config::readDatasetPaths("does_not_exist.json");
  EXPECT_FALSE(paths.has_value());
}

TEST(ConfigReader, BadJsonReturnsNullopt) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_cfg_bad";
  fs::remove_all(tmp);
  fs::create_directories(tmp);

  const fs::path cfg = tmp / "cfg.json";
  writeTextFile(cfg, "{ this is not json }");

  auto paths = slam_stack::config::readDatasetPaths(cfg, tmp);
  EXPECT_FALSE(paths.has_value());
}

TEST(ConfigReader, ReadsAndResolvesRelativePaths) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_cfg_ok";
  fs::remove_all(tmp);
  fs::create_directories(tmp);

  const fs::path cfg = tmp / "cfg.json";
  writeTextFile(cfg,
                R"({
  "kitti": {
    "calib_root": "kitti/calib",
    "velodyne_root": "kitti/velo",
    "poses_root": "kitti/poses"
  }
})");

  auto paths = slam_stack::config::readDatasetPaths(cfg, tmp);
  ASSERT_TRUE(paths.has_value());

  EXPECT_EQ(paths->calib_root, tmp / "kitti/calib");
  EXPECT_EQ(paths->velodyne_root, tmp / "kitti/velo");
  EXPECT_EQ(paths->poses_root, tmp / "kitti/poses");
}

TEST(DataLoader, LoadMetadataFailsIfTimesMissing) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_no_times";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  // Create bin dir but not times file
  fs::create_directories(paths.velodyne_root / "sequences/00/velodyne");
  writeKittiBin(paths.velodyne_root / "sequences/00/velodyne/000000.bin",
                {1, 2, 3, 4});  // one point

  DataLoader loader("00", paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadMetadataFailsIfBinDirMissing) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_no_bin";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  // Create times file but no velodyne dir
  writeTextFile(paths.calib_root / "sequences/00/times.txt", "0.0\n");

  DataLoader loader("00", paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadMetadataFailsIfTimesBadLine) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_bad_times";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  writeTextFile(paths.calib_root / "sequences/00/times.txt", "not_a_number\n");

  fs::create_directories(paths.velodyne_root / "sequences/00/velodyne");
  writeKittiBin(paths.velodyne_root / "sequences/00/velodyne/000000.bin", {1, 2, 3, 4});

  DataLoader loader("00", paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadMetadataFailsIfCountMismatch) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_mismatch";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  // 2 timestamps
  writeTextFile(paths.calib_root / "sequences/00/times.txt", "0.0\n0.1\n");

  // 1 bin
  fs::create_directories(paths.velodyne_root / "sequences/00/velodyne");
  writeKittiBin(paths.velodyne_root / "sequences/00/velodyne/000000.bin", {1, 2, 3, 4});

  DataLoader loader("00", paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadOneScanSuccess) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_ok";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  // 1 timestamp = 0.1s
  writeTextFile(paths.calib_root / "sequences/00/times.txt", "1.000000e-01\n");

  // 2 points = 8 floats (x y z i)
  fs::create_directories(paths.velodyne_root / "sequences/00/velodyne");
  writeKittiBin(paths.velodyne_root / "sequences/00/velodyne/000000.bin",
                {1.f, 2.f, 3.f, 0.5f, -1.f, -2.f, -3.f, 0.25f});

  DataLoader loader("00", paths);
  ASSERT_TRUE(loader.loadSequenceMetadata());

  auto scan = loader.loadLidarScan(0);
  ASSERT_TRUE(scan.has_value());
  EXPECT_EQ(scan->index, 0u);
  ASSERT_EQ(scan->points.size(), 2u);
  EXPECT_FLOAT_EQ(scan->points[0].x, 1.f);
  EXPECT_FLOAT_EQ(scan->points[0].intensity, 0.5f);

  // timestamp: 0.1s -> 100,000,000ns (with truncation)
  EXPECT_EQ(scan->t.val.count(), 100'000'000);
}

TEST(DataLoader, LoadScanFailsIfMetadataNotLoaded) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_nometa";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};
  DataLoader loader("00", paths);

  auto scan = loader.loadLidarScan(0);
  EXPECT_FALSE(scan.has_value());
}

TEST(DataLoader, LoadScanFailsIfBinSizeInvalid) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_badbin";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "calib", tmp / "velo", tmp / "poses"};

  writeTextFile(paths.calib_root / "sequences/00/times.txt", "0.0\n");

  fs::create_directories(paths.velodyne_root / "sequences/00/velodyne");
  // Write 1 float = 4 bytes (invalid, not multiple of 16)
  writeKittiBin(paths.velodyne_root / "sequences/00/velodyne/000000.bin", {1.f});

  DataLoader loader("00", paths);
  ASSERT_TRUE(loader.loadSequenceMetadata());

  auto scan = loader.loadLidarScan(0);
  EXPECT_FALSE(scan.has_value());
}
