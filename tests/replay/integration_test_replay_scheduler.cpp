#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include "kitti/DataLoader.hpp"
#include "replay/ReplayClock.hpp"
#include "replay/ReplayScheduler.hpp"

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

// Builds a synthetic KITTI-raw drive with `scan_count` scans, `spacing` apart, at
// `root`, and returns its DatasetPaths. Self-contained: no real KITTI data needed.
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

class ReplaySchedulerIntegrationTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const fs::path root = fs::temp_directory_path() / "slam_stack_replay_scheduler_it";
    // 10Hz spacing, matching real KITTI Velodyne rate.
    const auto paths = make_dataset(root, 25, std::chrono::milliseconds(100));

    loader_ = std::make_unique<slam_stack::data_loader::DataLoader>(paths);
    ASSERT_TRUE(loader_->loadSequenceMetadata()) << "loadSequenceMetadata() failed";

    ts_.reserve(loader_->windows().size());
    for (const auto& w : loader_->windows()) {
      ts_.push_back(w.trigger.since_epoch);
    }

    constexpr static std::size_t clamp_upper_bound = 50;
    default_end_ = std::min<std::size_t>(clamp_upper_bound, ts_.size());
  }

  void runReplay(std::size_t start_index, std::size_t end_index, double speed,
                 slam_stack::replay::ReplayScheduler::LoadFn load_fn,
                 slam_stack::replay::ReplayScheduler::EmitFn emit_fn,
                 slam_stack::replay::ReplayScheduler::WaitFn wait_fn) {
    slam_stack::replay::ReplayClock clock(speed);
    slam_stack::replay::ReplayScheduler sched(ts_, clock, load_fn, emit_fn, wait_fn);
    sched.run(start_index, end_index);
  }

  std::size_t default_end_;
  std::unique_ptr<slam_stack::data_loader::DataLoader> loader_;
  std::vector<std::chrono::nanoseconds> ts_;
};

TEST_F(ReplaySchedulerIntegrationTest, EmitsInOrderAndTimestampsMonotonic) {
  const std::size_t start_index = 0;
  const std::size_t end_index = 20;
  const double speed = 5.0;
  const std::size_t expected = end_index - start_index;

  std::vector<std::size_t> emitted_indices;  // declared here, lambdas capture these
  std::vector<std::chrono::nanoseconds> emitted_ts;
  emitted_indices.reserve(end_index - start_index);
  emitted_ts.reserve(end_index - start_index);

  std::optional<slam_stack::data_types::LidarScan> last_scan;

  auto load_fn = [&](std::size_t idx) -> bool {
    last_scan = loader_->loadScan(static_cast<uint32_t>(idx));
    return last_scan.has_value();
  };

  auto emit_fn = [&](std::size_t idx, std::chrono::nanoseconds ts_value) {
    emitted_indices.push_back(idx);
    emitted_ts.push_back(ts_value);
    ASSERT_TRUE(last_scan.has_value()) << "emit_fn called without a successfully loaded scan";
    EXPECT_EQ(last_scan->index, static_cast<uint32_t>(idx))
        << "Loaded scan index does not match emitted index";
  };

  auto wait_fn = [](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };

  runReplay(start_index, end_index, speed, load_fn, emit_fn, wait_fn);  // no assignment

  ASSERT_EQ(emitted_indices.size(), expected);
  ASSERT_EQ(emitted_ts.size(), expected);

  for (std::size_t i = 0; i < expected; ++i) {
    EXPECT_EQ(emitted_indices[i], start_index + i);
  }

  for (std::size_t i = 0; i < expected; ++i) {
    const std::size_t dataset_idx = start_index + i;
    EXPECT_EQ(emitted_ts[i], ts_[dataset_idx])
        << "Emitted timestamp does not match dataset timestamp at index " << dataset_idx;
    if (i + 1 < expected) {
      EXPECT_LE(emitted_ts[i], emitted_ts[i + 1]) << "Emitted timestamps are not monotonic";
    }
  }
}

TEST_F(ReplaySchedulerIntegrationTest, EmitsCorrectRangeWhenStartIndexNonZero) {
  const std::size_t start_index = 3;
  const std::size_t end_index = 20;
  const double speed = 5.0;
  const std::size_t expected = end_index - start_index;

  std::vector<std::size_t> emitted_indices;  // declared here, lambdas capture these
  std::vector<std::chrono::nanoseconds> emitted_ts;
  emitted_indices.reserve(end_index - start_index);
  emitted_ts.reserve(end_index - start_index);

  std::optional<slam_stack::data_types::LidarScan> last_scan;

  auto load_fn = [&](std::size_t idx) -> bool {
    last_scan = loader_->loadScan(static_cast<uint32_t>(idx));
    return last_scan.has_value();
  };

  auto emit_fn = [&](std::size_t idx, std::chrono::nanoseconds ts_value) {
    emitted_indices.push_back(idx);
    emitted_ts.push_back(ts_value);
    ASSERT_TRUE(last_scan.has_value()) << "emit_fn called without a successfully loaded scan";
    EXPECT_EQ(last_scan->index, static_cast<uint32_t>(idx))
        << "Loaded scan index does not match emitted index";
  };

  auto wait_fn = [](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };

  runReplay(start_index, end_index, speed, load_fn, emit_fn, wait_fn);  // no assignment

  ASSERT_EQ(emitted_indices.size(), expected);
  ASSERT_EQ(emitted_ts.size(), expected);

  for (std::size_t i = 0; i < expected; ++i) {
    EXPECT_EQ(emitted_indices[i], start_index + i);
  }

  for (std::size_t i = 0; i < expected; ++i) {
    const std::size_t dataset_idx = start_index + i;
    EXPECT_EQ(emitted_ts[i], ts_[dataset_idx])
        << "Emitted timestamp does not match dataset timestamp at index " << dataset_idx;
    if (i + 1 < expected) {
      EXPECT_LE(emitted_ts[i], emitted_ts[i + 1]) << "Emitted timestamps are not monotonic";
    }
  }
}

TEST_F(ReplaySchedulerIntegrationTest, StopsWhenStopRequested) {
  const std::size_t start_index = 0;
  const std::size_t end_index = 20;
  const double speed = 5.0;

  constexpr std::size_t kStopAfterEmits = 5;
  std::size_t emit_count = 0;

  std::vector<std::size_t> emitted_indices;
  std::vector<std::chrono::nanoseconds> emitted_ts;
  emitted_indices.reserve(end_index - start_index);
  emitted_ts.reserve(end_index - start_index);
  std::atomic_bool external_stop{false};

  std::optional<slam_stack::data_types::LidarScan> last_scan;
  slam_stack::replay::ReplayClock clock(speed);

  auto load_fn = [&](std::size_t idx) -> bool {
    last_scan = loader_->loadScan(static_cast<uint32_t>(idx));
    return last_scan.has_value();
  };

  auto emit_fn = [&](std::size_t idx, std::chrono::nanoseconds ts_value) {
    emitted_indices.push_back(idx);
    emitted_ts.push_back(ts_value);
    ASSERT_TRUE(last_scan.has_value()) << "emit_fn called without a successfully loaded scan";
    EXPECT_EQ(last_scan->index, static_cast<uint32_t>(idx))
        << "Loaded scan index does not match emitted index";

    if (++emit_count == kStopAfterEmits) {
      external_stop.store(true, std::memory_order_relaxed);
    }
  };

  auto wait_fn = [](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };
  auto should_stop_fn = [&]() { return external_stop.load(std::memory_order_relaxed); };

  slam_stack::replay::ReplayScheduler sched(ts_, clock, load_fn, emit_fn, wait_fn, should_stop_fn);
  sched.run(start_index, end_index);

  ASSERT_EQ(emitted_indices.size(), kStopAfterEmits);
  ASSERT_EQ(emitted_ts.size(), kStopAfterEmits);

  for (std::size_t i = 0; i < emitted_indices.size(); ++i) {
    EXPECT_EQ(emitted_indices[i], start_index + i);
  }

  for (std::size_t i = 0; i < emitted_ts.size(); ++i) {
    EXPECT_EQ(emitted_ts[i], ts_[start_index + i])
        << "Emitted timestamp does not match dataset timestamp at index " << start_index + i;
    if (i + 1 < emitted_ts.size()) {
      EXPECT_LE(emitted_ts[i], emitted_ts[i + 1]) << "Emitted timestamps are not monotonic";
    }
  }
}

TEST_F(ReplaySchedulerIntegrationTest, ThrowsOnInvalidIndexRange) {
  const std::size_t n = ts_.size();

  auto load_fn = [](std::size_t) -> bool { return true; };
  auto emit_fn = [](std::size_t, std::chrono::nanoseconds) {};
  auto wait_fn = [](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };

  // start_index >= n
  EXPECT_THROW(runReplay(n, n, 1.0, load_fn, emit_fn, wait_fn), std::out_of_range);

  // end_index > n
  EXPECT_THROW(runReplay(0, n + 1, 1.0, load_fn, emit_fn, wait_fn), std::out_of_range);

  // end_index < start_index
  EXPECT_THROW(runReplay(10, 5, 1.0, load_fn, emit_fn, wait_fn), std::out_of_range);
}

TEST_F(ReplaySchedulerIntegrationTest, HigherReplaySpeedReducesWallTime) {
  const std::size_t start_index = 0;
  const std::size_t end_index = 20;

  auto load_fn = [&](std::size_t idx) -> bool {
    return loader_->loadScan(static_cast<uint32_t>(idx)).has_value();
  };
  auto emit_fn = [](std::size_t, std::chrono::nanoseconds) {};
  auto wait_fn = [](std::chrono::nanoseconds d) { std::this_thread::sleep_for(d); };

  const auto t0_slow = std::chrono::steady_clock::now();
  runReplay(start_index, end_index, 2.0, load_fn, emit_fn, wait_fn);
  const auto slow_duration = std::chrono::steady_clock::now() - t0_slow;

  const auto t0_fast = std::chrono::steady_clock::now();
  runReplay(start_index, end_index, 10.0, load_fn, emit_fn, wait_fn);
  const auto fast_duration = std::chrono::steady_clock::now() - t0_fast;

  EXPECT_LT(fast_duration, slow_duration)
      << "Expected faster replay speed to complete in less wall time";
}

TEST(ReplaySchedulerStopIntegrationTest, StopsViaExternalShouldStopCallbackDuringWait) {
  using ns = std::chrono::nanoseconds;

  const std::vector<ns> timestamps = {
      ns{0},
      std::chrono::milliseconds{50},
      std::chrono::milliseconds{100},
  };

  slam_stack::replay::ReplayClock clock(1.0);

  std::size_t load_calls = 0;
  std::size_t emit_calls = 0;
  std::size_t wait_calls = 0;
  std::atomic_bool external_stop{false};

  auto load_fn = [&](std::size_t) -> bool {
    ++load_calls;
    return true;
  };

  auto emit_fn = [&](std::size_t, ns) { ++emit_calls; };

  auto wait_fn = [&](ns) {
    ++wait_calls;
    external_stop.store(true, std::memory_order_relaxed);
  };

  auto should_stop_fn = [&]() { return external_stop.load(std::memory_order_relaxed); };

  slam_stack::replay::ReplayScheduler sched(timestamps, clock, load_fn, emit_fn, wait_fn,
                                            should_stop_fn);
  sched.run(0, 0);

  EXPECT_EQ(load_calls, 1u);
  EXPECT_EQ(emit_calls, 1u);
  EXPECT_GE(wait_calls, 1u);
}
