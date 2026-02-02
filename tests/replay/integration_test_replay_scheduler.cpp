#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <thread>
#include <vector>

#include "config/ConfigReader.hpp"
#include "kitti/DataLoader.hpp"
#include "replay/ReplayClock.hpp"
#include "replay/ReplayScheduler.hpp"

const std::string seq = "00";
const std::filesystem::path json_path = "../../src/config/dataset_config.json";

TEST(ReplaySchedulerIntegration, EmitsInOrderAndTimestampsMonotonic) {
  std::optional<slam_stack::data_loader::DatasetPaths> data_paths =
      slam_stack::config::readDatasetPaths(json_path);

  ASSERT_TRUE(data_paths.has_value()) << "readDatasetPaths() failed";

  slam_stack::data_loader::DataLoader loader(seq, data_paths.value());
  ASSERT_TRUE(loader.loadSequenceMetadata()) << "loadSequenceMetadata() failed";

  slam_stack::replay::ReplayClock clock(5.0);

  std::optional<slam_stack::data_types::LidarScan> last_scan;
  std::vector<std::size_t> emitted_indices;
  std::vector<std::chrono::nanoseconds> emitted_ts;

  auto load_fn = [&](std::size_t idx) -> bool {
    last_scan = loader.loadLidarScan(static_cast<uint32_t>(idx));
    return last_scan.has_value();
  };

  auto emit_fn = [&](std::size_t idx, std::chrono::nanoseconds ts) {
    emitted_indices.push_back(idx);
    emitted_ts.push_back(ts);

    ASSERT_TRUE(last_scan.has_value());
    EXPECT_EQ(last_scan.value().index, static_cast<uint32_t>(idx));
  };

  auto wait_fn = [&](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };

  std::optional<slam_stack::data_types::SequenceMetadata> metadata = loader.metadata();
  std::vector<std::chrono::nanoseconds> ts;
  for (const auto& t : metadata.value().times) {
    ts.push_back(t.val);
  }

  std::size_t start_index = 0;
  std::size_t end_index = 20;

  slam_stack::replay::ReplayScheduler sched(ts, clock, load_fn, emit_fn, wait_fn);
  sched.run(start_index, end_index);

  ASSERT_EQ(emitted_indices.size(), (end_index - start_index));
  ASSERT_EQ(emitted_ts.size(), (end_index - start_index));

  for (std::size_t i = 0; i < (end_index - start_index); ++i) {
    EXPECT_EQ(emitted_indices[i], i);
  }

  for (std::size_t i = 0; i < (end_index - start_index); ++i) {
    EXPECT_EQ(emitted_ts[i], ts[i]);
    if (i + 1 < (end_index - start_index)) {
      EXPECT_LE(emitted_ts[i], emitted_ts[i + 1]);
    }
  }
}
