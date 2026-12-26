#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "kitti/DataLoader.hpp"
#include "odometry/Odometry.hpp"
#include "pipeline/PipelineRunner.hpp"
#include "preprocessor/PreprocessorTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace fs = std::filesystem;

namespace {

const char* kOxtsLine =
    "48.98254523586602 8.39036610004500 116.38214111328000 0.04220300000000 "
    "0.02227500000000 1.03959632679490 5.91181523139241 3.74403859294320 6.98390467761731 "
    "0.18333130383767 0.15356837236718 1.18885125806239 0.75031638425215 13.01972102311150 "
    "1.31792569712924 0.31758112691796 13.02640423573430 0.17625848913349 0.19206552946943 "
    "0.02318471760338 0.17653084596196 0.19117402913689 0.02936293384653 0.07707788269017 "
    "0.01627882059610 4.00000000000000 8.00000000000000 -1.00000000000000 -1.00000000000000 "
    "-1.00000000000000";

void write_text_file(const fs::path& path, const std::string& content) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path);
  if (!out.is_open()) {
    throw std::runtime_error("failed to open text file for writing");
  }
  out << content;
}

void write_kitti_bin(const fs::path& path, const std::vector<float>& floats) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary);
  if (!out.is_open()) {
    throw std::runtime_error("failed to open bin file for writing");
  }
  out.write(reinterpret_cast<const char*>(floats.data()),
            static_cast<std::streamsize>(floats.size() * sizeof(float)));
  if (!out.good()) {
    throw std::runtime_error("failed to write bin file");
  }
}

// Formats a "YYYY-MM-DD HH:MM:SS.fffffffff" timestamp at a fixed base instant plus
// `offset` (assumed small enough to stay within the same minute).
std::string format_timestamp(std::chrono::nanoseconds offset) {
  const int64_t total_ns = offset.count();
  const int64_t extra_seconds = total_ns / 1'000'000'000LL;
  const int64_t frac_ns = total_ns % 1'000'000'000LL;
  const int64_t second = 34 + extra_seconds;

  char buf[64];
  std::snprintf(buf, sizeof(buf), "2011-10-03 12:55:%02lld.%09lld\n", (long long)second,
                (long long)frac_ns);
  return buf;
}

slam_stack::data_loader::DatasetPaths make_dataset(const fs::path& root, std::size_t scan_count,
                                                    std::chrono::nanoseconds spacing) {
  fs::remove_all(root);

  slam_stack::data_loader::DatasetPaths paths{root / "velodyne_points", root / "oxts"};

  std::string ts_trigger;
  std::string ts_oxts;
  for (std::size_t i = 0; i < scan_count; ++i) {
    const auto offset = spacing * static_cast<int64_t>(i);
    ts_trigger += format_timestamp(offset);
    ts_oxts += format_timestamp(offset);

    char name[32];
    std::snprintf(name, sizeof(name), "%010zu.bin", i);
    write_kitti_bin(paths.velodyne_points_root / "data" / name, {1.0f, 2.0f, 3.0f, 0.5f});

    char oname[32];
    std::snprintf(oname, sizeof(oname), "%010zu.txt", i);
    write_text_file(paths.oxts_root / "data" / oname, std::string(kOxtsLine) + "\n");
  }

  write_text_file(paths.velodyne_points_root / "timestamps.txt", ts_trigger);
  write_text_file(paths.velodyne_points_root / "timestamps_start.txt", ts_trigger);
  write_text_file(paths.velodyne_points_root / "timestamps_end.txt", ts_trigger);
  write_text_file(paths.oxts_root / "timestamps.txt", ts_oxts);

  return paths;
}

}  // namespace

TEST(PipelineRunnerIntegration, ProcessesSyntheticDatasetAndCollectsStats) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_complete";
  const auto paths = make_dataset(root, 6, std::chrono::milliseconds(1));

  slam_stack::data_loader::DataLoader loader(paths);
  slam_stack::replay::ReplayClock clock(1000.0);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false},
      slam_stack::odometry::OdometryParams{1.0f, 100.0f, 0.1f});

  runner.start();
  runner.join();

  const auto stats = runner.stats();
  EXPECT_EQ(stats.stop_reason, slam_stack::pipeline::PipelineStopReason::kCompleted);
  EXPECT_EQ(stats.processed_scans, 6u);
  EXPECT_EQ(stats.load_failures, 0u);
  EXPECT_EQ(stats.load_latency.sample_count, 6u);
  EXPECT_EQ(stats.queue_wait_latency.sample_count, 6u);
  EXPECT_EQ(stats.process_latency.sample_count, 6u);

  // Per-scan point recording is opt-in, so a default run keeps only the trajectory.
  EXPECT_EQ(runner.trajectory().size(), 6u);
  EXPECT_TRUE(runner.mapUpdates().empty());
  EXPECT_TRUE(runner.rawScans().empty());
  EXPECT_TRUE(runner.keyframes().empty());
}

TEST(PipelineRunnerIntegration, RecordsPerScanPointsWhenEnabled) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_record";
  const auto paths = make_dataset(root, 4, std::chrono::milliseconds(1));

  slam_stack::data_loader::DataLoader loader(paths);
  slam_stack::replay::ReplayClock clock(1000.0);
  slam_stack::pipeline::PipelineParams params{2, 0, 0};
  params.record_map_updates = true;
  params.record_raw_scans = true;
  params.record_keyframes = true;
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, params,
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false},
      slam_stack::odometry::OdometryParams{1.0f, 100.0f, 0.1f});

  runner.start();
  runner.join();

  ASSERT_EQ(runner.mapUpdates().size(), 4u);
  ASSERT_EQ(runner.rawScans().size(), 4u);
  EXPECT_EQ(runner.rawScans().front().size(), 1u);
  // Every synthetic scan is identical, so there is no motion to trigger a second keyframe.
  ASSERT_EQ(runner.keyframes().size(), 1u);
  EXPECT_EQ(runner.keyframes().front().trajectory_index, 0u);
}

TEST(PipelineRunnerIntegration, RequestStopTerminatesRunCleanly) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_stop";
  const auto paths = make_dataset(root, 12, std::chrono::milliseconds(25));

  slam_stack::data_loader::DataLoader loader(paths);
  slam_stack::replay::ReplayClock clock(0.1);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false},
      slam_stack::odometry::OdometryParams{1.0f, 100.0f, 0.1f});

  runner.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  runner.request_stop();
  runner.join();

  const auto stats = runner.stats();
  EXPECT_EQ(stats.stop_reason, slam_stack::pipeline::PipelineStopReason::kStopRequested);
  EXPECT_LT(stats.processed_scans, 12u);
}

TEST(PipelineRunnerIntegration, MetadataLoadFailureIsReported) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_bad_metadata";
  fs::remove_all(root);

  slam_stack::data_loader::DatasetPaths paths{root / "velodyne_points", root / "oxts"};
  slam_stack::data_loader::DataLoader loader(paths);
  slam_stack::replay::ReplayClock clock(1.0);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false},
      slam_stack::odometry::OdometryParams{1.0f, 100.0f, 0.1f});

  runner.start();
  runner.join();

  const auto stats = runner.stats();
  EXPECT_EQ(stats.stop_reason, slam_stack::pipeline::PipelineStopReason::kMetadataLoadFailed);
  EXPECT_EQ(stats.processed_scans, 0u);
  EXPECT_EQ(stats.load_latency.sample_count, 0u);
  EXPECT_EQ(stats.queue_wait_latency.sample_count, 0u);
  EXPECT_EQ(stats.process_latency.sample_count, 0u);
}
