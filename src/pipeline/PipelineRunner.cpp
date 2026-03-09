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
      started_{false} {}

PipelineRunner::~PipelineRunner() {
  request_stop();
  join();
}

void PipelineRunner::start() {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return;
  }
  {
    std::scoped_lock s_lock{stats_mutex_};
    stats_.stop_reason = PipelineStopReason::kRunning;
  }
  consumer_ = std::thread(&PipelineRunner::run_consumer_, this);
  producer_ = std::thread(&PipelineRunner::run_producer_, this);
}

void PipelineRunner::request_stop() {
  stop_.store(true, std::memory_order_relaxed);
  set_stop_reason_if_active_(PipelineStopReason::kStopRequested);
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

PipelineStats PipelineRunner::stats() const {
  std::scoped_lock s_lock{stats_mutex_};
  return stats_;
}

void PipelineRunner::update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample) {
  if (stats.sample_count == 0) {
    stats.min = sample;
    stats.max = sample;
  } else {
    if (sample < stats.min) {
      stats.min = sample;
    }
    if (sample > stats.max) {
      stats.max = sample;
    }
  }

  stats.sample_count++;
  stats.total += sample;
}

void PipelineRunner::set_stop_reason_if_active_(PipelineStopReason reason) {
  std::scoped_lock s_lock{stats_mutex_};
  if (stats_.stop_reason == PipelineStopReason::kNotStarted ||
      stats_.stop_reason == PipelineStopReason::kRunning) {
    stats_.stop_reason = reason;
  }
}

void PipelineRunner::run_producer_() {
  try {
    if (!loader_.loadSequenceMetadata()) {
      set_stop_reason_if_active_(PipelineStopReason::kMetadataLoadFailed);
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

      const auto load_start = std::chrono::steady_clock::now();
      auto scan_opt = loader_.loadLidarScan(static_cast<uint32_t>(idx));
      const auto load_end = std::chrono::steady_clock::now();
      const auto load_duration =
          std::chrono::duration_cast<std::chrono::nanoseconds>(load_end - load_start);

      {
        std::scoped_lock s_lock{stats_mutex_};
        update_stage_timing_(stats_.load_latency, load_duration);
      }

      if (!scan_opt) {
        {
          std::scoped_lock s_lock{stats_mutex_};
          stats_.load_failures++;
        }
        if (!stop_.load(std::memory_order_relaxed)) {
          set_stop_reason_if_active_(PipelineStopReason::kScanLoadFailed);
        }
        return false;
      }
      scan = std::move(*scan_opt);
      return true;
    };

    auto emit_fn = [&](std::size_t, std::chrono::nanoseconds) {
      if (!scan) {
        return;
      }

      const auto push_start = std::chrono::steady_clock::now();
      if (!q_.push(std::move(*scan))) {
        stop_.store(true, std::memory_order_relaxed);
      }
      const auto push_end = std::chrono::steady_clock::now();

      {
        std::scoped_lock s_lock{stats_mutex_};
        update_stage_timing_(
            stats_.queue_wait_latency,
            std::chrono::duration_cast<std::chrono::nanoseconds>(push_end - push_start));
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
    if (stop_.load(std::memory_order_relaxed)) {
      set_stop_reason_if_active_(PipelineStopReason::kStopRequested);
    } else {
      set_stop_reason_if_active_(PipelineStopReason::kCompleted);
    }
  } catch (const std::exception& e) {
    (void)e;
    stop_.store(true, std::memory_order_relaxed);
    set_stop_reason_if_active_(PipelineStopReason::kException);
  }
  q_.close();
}

void PipelineRunner::run_consumer_() {
  slam_stack::data_types::LidarScan scan;

  while (q_.pop(scan)) {
    const auto process_start = std::chrono::steady_clock::now();
    (void)scan.points.size();
    const auto process_end = std::chrono::steady_clock::now();

    std::scoped_lock s_lock{stats_mutex_};
    update_stage_timing_(
        stats_.process_latency,
        std::chrono::duration_cast<std::chrono::nanoseconds>(process_end - process_start));
    stats_.processed_scans++;
  }
}
}  // namespace slam_stack::pipeline
