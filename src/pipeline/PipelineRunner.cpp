#include "pipeline/PipelineRunner.hpp"

#include <chrono>
#include <optional>
#include <thread>
#include <vector>

#include "kitti/DataLoader.hpp"
#include "replay/ReplayClock.hpp"
#include "replay/ReplayScheduler.hpp"

namespace slam_stack::pipeline {
PipelineRunner::PipelineRunner(slam_stack::data_loader::DataLoader& loader,
                               slam_stack::replay::ReplayClock& clock, Params param)
    : param_{param},
      loader_{loader},
      clock_{clock},
      q_{param_.capacity},
      stop_{false},
      started_{false},
      processed_count_{0} {}

PipelineRunner::~PipelineRunner() {
  request_stop();
  join();
}

void PipelineRunner::start() {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return;
  }
  consumer_ = std::thread(&PipelineRunner::run_consumer_, this);
  producer_ = std::thread(&PipelineRunner::run_producer_, this);
}

void PipelineRunner::request_stop() {
  stop_.store(true, std::memory_order_relaxed);
  q_.close();
}

void PipelineRunner::join() {
  if (producer_.joinable()) {
    producer_.join();
  }
  if (consumer_.joinable()) {
    consumer_.join();
  }
}

void PipelineRunner::run_producer_() {
  try {
    if (!loader_.loadSequenceMetadata()) {
      q_.close();
      return;
    }

    const auto& metadata = loader_.metadata().value();

    std::vector<std::chrono::nanoseconds> timestamps;
    timestamps.reserve(metadata.times.size());
    for (const auto& time : metadata.times) {
      timestamps.push_back(time.val);
    }

    std::optional<slam_stack::data_types::LidarScan> scan;

    auto load_fn = [&](std::size_t idx) -> bool {
      if (stop_.load(std::memory_order_relaxed)) {
        return false;
      }
      auto scan_opt = loader_.loadLidarScan(static_cast<uint32_t>(idx));
      if (!scan_opt) {
        return false;
      }
      scan = std::move(*scan_opt);
      return true;
    };

    auto emit_fn = [&](std::size_t, std::chrono::nanoseconds) {
      if (!scan) {
        return;
      }
      if (!q_.push(std::move(*scan))) {
        stop_.store(true, std::memory_order_relaxed);
      }

      scan.reset();
    };

    auto wait_fn = [&](std::chrono::nanoseconds duration) {
      if (duration.count() <= 0) {
        return;
      }
      std::this_thread::sleep_for(duration);
    };

    auto should_stop_fn = [&]() { return stop_.load(std::memory_order_relaxed); };
    slam_stack::replay::ReplayScheduler sched(timestamps, clock_, load_fn, emit_fn, wait_fn,
                                              should_stop_fn);
    sched.run(param_.start_index, param_.end_index);
  } catch (const std::exception& e) {
    stop_.store(true, std::memory_order_relaxed);
  }
  q_.close();
}

void PipelineRunner::run_consumer_() {
  slam_stack::data_types::LidarScan scan;

  while (q_.pop(scan)) {
    (void)scan.points.size();
    processed_count_++;
  }
}
}  // namespace slam_stack::pipeline
