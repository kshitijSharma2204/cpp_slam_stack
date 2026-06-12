#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "kitti/DataLoader.hpp"
#include "pipeline/PipelineRunner.hpp"
#include "preprocessor/PreprocessorTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace fs = std::filesystem;

namespace {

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

slam_stack::data_loader::DatasetPaths make_dataset(const fs::path& root, const std::string& seq_id,
                                                   std::size_t scan_count,
                                                   std::chrono::milliseconds spacing) {
  fs::remove_all(root);

  slam_stack::data_loader::DatasetPaths paths{root / "calib", root / "velo", root / "poses"};
  const fs::path times_path = paths.calib_root / "sequences" / seq_id / "times.txt";
  const fs::path velo_dir = paths.velodyne_root / "sequences" / seq_id / "velodyne";

  std::string times_content;
  times_content.reserve(scan_count * 16);
  for (std::size_t i = 0; i < scan_count; ++i) {
    const double seconds =
        static_cast<double>((spacing * static_cast<int64_t>(i)).count()) / 1000.0;
    times_content += std::to_string(seconds);
    times_content += "\n";

    const fs::path bin_path = velo_dir / (std::string(6 - std::to_string(i).size(), '0') +
                                          std::to_string(i) + ".bin");
    write_kitti_bin(bin_path, {1.0f, 2.0f, 3.0f, 0.5f});
  }

  write_text_file(times_path, times_content);
  return paths;
}

}  // namespace

TEST(PipelineRunnerIntegration, ProcessesSyntheticDatasetAndCollectsStats) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_complete";
  const auto paths = make_dataset(root, "00", 6, std::chrono::milliseconds(1));

  slam_stack::data_loader::DataLoader loader("00", paths);
  slam_stack::replay::ReplayClock clock(1000.0);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false});

  runner.start();
  runner.join();

  const auto stats = runner.stats();
  EXPECT_EQ(stats.stop_reason, slam_stack::pipeline::PipelineStopReason::kCompleted);
  EXPECT_EQ(stats.processed_scans, 6u);
  EXPECT_EQ(stats.load_failures, 0u);
  EXPECT_EQ(stats.load_latency.sample_count, 6u);
  EXPECT_EQ(stats.queue_wait_latency.sample_count, 6u);
  EXPECT_EQ(stats.process_latency.sample_count, 6u);
}

TEST(PipelineRunnerIntegration, RequestStopTerminatesRunCleanly) {
  const fs::path root = fs::temp_directory_path() / "slam_stack_pipeline_stop";
  const auto paths = make_dataset(root, "00", 12, std::chrono::milliseconds(25));

  slam_stack::data_loader::DataLoader loader("00", paths);
  slam_stack::replay::ReplayClock clock(0.1);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false});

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

  slam_stack::data_loader::DatasetPaths paths{root / "calib", root / "velo", root / "poses"};
  slam_stack::data_loader::DataLoader loader("00", paths);
  slam_stack::replay::ReplayClock clock(1.0);
  slam_stack::pipeline::PipelineRunner runner(
      loader, clock, {2, 0, 0},
      slam_stack::preprocessor::PreprocessorParams{0.0f, 0.0f, 0.0f, false, false, false});

  runner.start();
  runner.join();

  const auto stats = runner.stats();
  EXPECT_EQ(stats.stop_reason, slam_stack::pipeline::PipelineStopReason::kMetadataLoadFailed);
  EXPECT_EQ(stats.processed_scans, 0u);
  EXPECT_EQ(stats.load_latency.sample_count, 0u);
  EXPECT_EQ(stats.queue_wait_latency.sample_count, 0u);
  EXPECT_EQ(stats.process_latency.sample_count, 0u);
}
