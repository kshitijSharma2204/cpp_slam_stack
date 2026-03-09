#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <thread>
#include <vector>

#include "config/ConfigReader.hpp"
#include "kitti/DataLoader.hpp"
#include "replay/ReplayClock.hpp"
#include "replay/ReplayScheduler.hpp"

class ReplaySchedulerIntegrationTest : public ::testing::Test {
 protected:
  void SetUp() override {
    paths_ = slam_stack::config::readDatasetPaths(json_path);
    ASSERT_TRUE(paths_.has_value()) << "readDatasetPaths() failed";

    loader_ = std::make_unique<slam_stack::data_loader::DataLoader>(seq_, paths_.value());
    ASSERT_TRUE(loader_->loadSequenceMetadata()) << "loadSequenceMetadata() failed";

    metadata_ = loader_->metadata();
    ASSERT_TRUE(metadata_.has_value()) << "metadata() is empty after loadSequenceMetadata()";

    ts_.reserve(metadata_->times.size());
    for (const auto& t : metadata_->times) {
      ts_.push_back(t.val);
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

  const std::string seq_ = "00";
  const std::filesystem::path json_path = "../../src/config/dataset_config.json";
  std::size_t default_end_;
  std::optional<slam_stack::data_loader::DatasetPaths> paths_;
  std::unique_ptr<slam_stack::data_loader::DataLoader> loader_;
  std::optional<slam_stack::data_types::SequenceMetadata> metadata_;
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
    last_scan = loader_->loadLidarScan(static_cast<uint32_t>(idx));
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
    last_scan = loader_->loadLidarScan(static_cast<uint32_t>(idx));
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
    last_scan = loader_->loadLidarScan(static_cast<uint32_t>(idx));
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
    return loader_->loadLidarScan(static_cast<uint32_t>(idx)).has_value();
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
