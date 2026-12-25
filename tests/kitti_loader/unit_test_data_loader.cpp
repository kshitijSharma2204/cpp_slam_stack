#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

#include "kitti/CalibParser.hpp"
#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"
#include "kitti/OxtsLoader.hpp"
#include "kitti/TimestampParser.hpp"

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

static const char* kOxtsLine =
    "48.98254523586602 8.39036610004500 116.38214111328000 0.04220300000000 "
    "0.02227500000000 1.03959632679490 5.91181523139241 3.74403859294320 6.98390467761731 "
    "0.18333130383767 0.15356837236718 1.18885125806239 0.75031638425215 13.01972102311150 "
    "1.31792569712924 0.31758112691796 13.02640423573430 0.17625848913349 0.19206552946943 "
    "0.02318471760338 0.17653084596196 0.19117402913689 0.02936293384653 0.07707788269017 "
    "0.01627882059610 4.00000000000000 8.00000000000000 -1.00000000000000 -1.00000000000000 "
    "-1.00000000000000";

// -------------------- TimestampParser --------------------

TEST(TimestampParser, MissingFileFails) {
  std::vector<slam_stack::data_types::Timestamp> out;
  EXPECT_FALSE(slam_stack::kitti::parseTimestampFile("does_not_exist.txt", out));
}

TEST(TimestampParser, ParsesValidLines) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_ts_ok" / "timestamps.txt";
  fs::remove_all(tmp.parent_path());
  writeTextFile(tmp,
                "2011-10-03 12:55:34.934675232\n"
                "2011-10-03 12:55:35.038322640\n");

  std::vector<slam_stack::data_types::Timestamp> out;
  ASSERT_TRUE(slam_stack::kitti::parseTimestampFile(tmp, out));
  ASSERT_EQ(out.size(), 2u);
  EXPECT_LT(out[0].since_epoch, out[1].since_epoch);
}

TEST(TimestampParser, MalformedLineFails) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_ts_bad" / "timestamps.txt";
  fs::remove_all(tmp.parent_path());
  writeTextFile(tmp, "not-a-timestamp\n");

  std::vector<slam_stack::data_types::Timestamp> out;
  EXPECT_FALSE(slam_stack::kitti::parseTimestampFile(tmp, out));
}

// -------------------- OxtsLoader --------------------

TEST(OxtsLoader, MissingDirFails) {
  auto frames = slam_stack::kitti::loadOxtsFrames("does_not_exist");
  EXPECT_FALSE(frames.has_value());
}

TEST(OxtsLoader, LoadsMatchingFramesAndTimestamps) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_oxts_ok";
  fs::remove_all(root);

  writeTextFile(root / "data" / "0000000000.txt", std::string(kOxtsLine) + "\n");
  writeTextFile(root / "timestamps.txt", "2011-10-03 12:55:34.997992704\n");

  auto frames = slam_stack::kitti::loadOxtsFrames(root);
  ASSERT_TRUE(frames.has_value());
  ASSERT_EQ(frames->size(), 1u);
  EXPECT_DOUBLE_EQ((*frames)[0].lat, 48.98254523586602);
  EXPECT_EQ((*frames)[0].navstat, 4);
  EXPECT_EQ((*frames)[0].numsats, 8);
  EXPECT_EQ((*frames)[0].posmode, -1);
}

TEST(OxtsLoader, CountMismatchFails) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_oxts_mismatch";
  fs::remove_all(root);

  writeTextFile(root / "data" / "0000000000.txt", std::string(kOxtsLine) + "\n");
  // 2 timestamps, 1 data file
  writeTextFile(root / "timestamps.txt",
                "2011-10-03 12:55:34.997992704\n2011-10-03 12:55:35.097991168\n");

  auto frames = slam_stack::kitti::loadOxtsFrames(root);
  EXPECT_FALSE(frames.has_value());
}

// -------------------- CalibParser --------------------

TEST(CalibParser, MissingFileFails) {
  EXPECT_FALSE(slam_stack::kitti::parseRigidCalib("does_not_exist.txt").has_value());
}

TEST(CalibParser, ParsesIdentityRotationAndTranslation) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_calib_ok" / "calib.txt";
  fs::remove_all(tmp.parent_path());
  writeTextFile(tmp,
                "calib_time: 15-Mar-2012 11:45:23\n"
                "R: 1.0 0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0\n"
                "T: 1.0 2.0 3.0\n");

  auto se3 = slam_stack::kitti::parseRigidCalib(tmp);
  ASSERT_TRUE(se3.has_value());
  EXPECT_NEAR(se3->translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(se3->translation().y(), 2.0, 1e-9);
  EXPECT_NEAR(se3->translation().z(), 3.0, 1e-9);
  EXPECT_TRUE(se3->rotationMatrix().isApprox(Eigen::Matrix3d::Identity(), 1e-9));
}

TEST(CalibParser, MissingRLineFails) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_calib_nor" / "calib.txt";
  fs::remove_all(tmp.parent_path());
  writeTextFile(tmp, "T: 1.0 2.0 3.0\n");

  EXPECT_FALSE(slam_stack::kitti::parseRigidCalib(tmp).has_value());
}

// -------------------- DataLoader --------------------

static void writeDrive(const fs::path& velo_root, const fs::path& oxts_root,
                          int num_scans) {
  std::string ts_trigger;
  std::string ts_start;
  std::string ts_end;
  std::string ts_oxts;
  for (int i = 0; i < num_scans; ++i) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "2011-10-03 12:55:%02d.000000000\n", 34 + i);
    ts_trigger += buf;
    std::snprintf(buf, sizeof(buf), "2011-10-03 12:55:%02d.900000000\n", 33 + i);
    ts_start += buf;
    std::snprintf(buf, sizeof(buf), "2011-10-03 12:55:%02d.100000000\n", 34 + i);
    ts_end += buf;
    std::snprintf(buf, sizeof(buf), "2011-10-03 12:55:%02d.050000000\n", 34 + i);
    ts_oxts += buf;

    char name[32];
    std::snprintf(name, sizeof(name), "%010d.bin", i);
    writeKittiBin(velo_root / "data" / name, {1.f, 2.f, 3.f, 0.5f});

    char oname[32];
    std::snprintf(oname, sizeof(oname), "%010d.txt", i);
    writeTextFile(oxts_root / "data" / oname, std::string(kOxtsLine) + "\n");
  }
  writeTextFile(velo_root / "timestamps.txt", ts_trigger);
  writeTextFile(velo_root / "timestamps_start.txt", ts_start);
  writeTextFile(velo_root / "timestamps_end.txt", ts_end);
  writeTextFile(oxts_root / "timestamps.txt", ts_oxts);
}

TEST(DataLoader, LoadMetadataFailsIfTimestampStartMissing) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_no_start";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "velodyne_points", tmp / "oxts"};
  writeKittiBin(paths.velodyne_points_root / "data" / "0000000000.bin", {1.f, 2.f, 3.f, 0.5f});
  writeTextFile(paths.velodyne_points_root / "timestamps.txt",
                "2011-10-03 12:55:34.000000000\n");
  writeTextFile(paths.velodyne_points_root / "timestamps_end.txt",
                "2011-10-03 12:55:34.100000000\n");
  // timestamps_start.txt intentionally missing

  DataLoader loader(paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadMetadataFailsOnOxtsCountMismatch) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_mismatch";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "velodyne_points", tmp / "oxts"};
  writeDrive(paths.velodyne_points_root, paths.oxts_root, 2);
  // Remove one oxts data file so counts disagree.
  fs::remove(paths.oxts_root / "data" / "0000000001.txt");

  DataLoader loader(paths);
  EXPECT_FALSE(loader.loadSequenceMetadata());
}

TEST(DataLoader, LoadScanFailsIfMetadataNotLoaded) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_nometa";
  fs::remove_all(tmp);
  DatasetPaths paths{tmp / "velodyne_points", tmp / "oxts"};
  DataLoader loader(paths);
  EXPECT_FALSE(loader.loadScan(0).has_value());
}

TEST(DataLoader, LoadsScanWithWindowAndOxtsSuccessfully) {
  const fs::path tmp = fs::temp_directory_path() / "slam_stack_dl_ok";
  fs::remove_all(tmp);

  DatasetPaths paths{tmp / "velodyne_points", tmp / "oxts"};
  writeDrive(paths.velodyne_points_root, paths.oxts_root, 2);

  DataLoader loader(paths);
  ASSERT_TRUE(loader.loadSequenceMetadata());
  EXPECT_EQ(loader.scanCount(), 2u);

  auto scan = loader.loadScan(1);
  ASSERT_TRUE(scan.has_value());
  EXPECT_EQ(scan->index, 1u);
  ASSERT_EQ(scan->points.size(), 1u);
  EXPECT_FLOAT_EQ(scan->points[0].x, 1.f);
  EXPECT_LT(scan->window.start.since_epoch, scan->window.trigger.since_epoch);
  EXPECT_LT(scan->window.trigger.since_epoch, scan->window.end.since_epoch);
  EXPECT_DOUBLE_EQ(scan->oxts.lat, 48.98254523586602);

  EXPECT_FALSE(loader.loadScan(2).has_value());
}

TEST(CorrectVerticalAngle, RaisesElevationAndPreservesRangeAndBearing) {
  const slam_stack::data_types::PointXYZ_I point{3.0f, -4.0f, -1.0f, 0.7f};
  const double offset = 0.01;

  const auto corrected = slam_stack::data_loader::correctVerticalAngle(point, offset);

  const auto elevation = [](const auto& p) { return std::atan2(p.z, std::hypot(p.x, p.y)); };
  const auto range = [](const auto& p) { return std::hypot(p.x, p.y, p.z); };
  EXPECT_NEAR(elevation(corrected) - elevation(point), offset, 1e-6);
  EXPECT_NEAR(range(corrected), range(point), 1e-5);
  EXPECT_NEAR(std::atan2(corrected.y, corrected.x), std::atan2(point.y, point.x), 1e-6);
  EXPECT_FLOAT_EQ(corrected.intensity, point.intensity);
}

TEST(CorrectVerticalAngle, LeavesPointOnVerticalAxisUnchanged) {
  const auto corrected = slam_stack::data_loader::correctVerticalAngle({0.0f, 0.0f, 2.0f, 0.1f}, 0.01);

  EXPECT_FLOAT_EQ(corrected.x, 0.0f);
  EXPECT_FLOAT_EQ(corrected.z, 2.0f);
}
