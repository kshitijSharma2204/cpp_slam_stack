#include "pipeline/Producer.hpp"

#include <optional>
#include <thread>
#include <vector>

#include "replay/ReplayScheduler.hpp"

namespace slam_stack::pipeline {

Producer::Producer(data_loader::DataLoader& loader, replay::ReplayClock& clock,
                   BoundedQueue<data_types::LidarScan>& queue, std::atomic_bool& stop,
                   std::mutex& stats_mutex, PipelineStats& stats, PipelineParams params)
    : loader_{loader},
      clock_{clock},
      queue_{queue},
      stop_{stop},
      stats_mutex_{stats_mutex},
      stats_{stats},
      params_{params} {}

void Producer::update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample) {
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

void Producer::set_stop_reason_if_active_(PipelineStopReason reason) {
  std::scoped_lock s_lock{stats_mutex_};
  if (stats_.stop_reason == PipelineStopReason::kNotStarted ||
      stats_.stop_reason == PipelineStopReason::kRunning) {
    stats_.stop_reason = reason;
  }
}

void Producer::run() {
  try {
    if (!loader_.loadSequenceMetadata()) {
      set_stop_reason_if_active_(PipelineStopReason::kMetadataLoadFailed);
      queue_.close();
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
      if (!queue_.push(std::move(*scan))) {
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
    sched.run(params_.start_index, params_.end_index);
    if (stop_.load(std::memory_order_relaxed)) {
      set_stop_reason_if_active_(PipelineStopReason::kStopRequested);
    } else {
      set_stop_reason_if_active_(PipelineStopReason::kCompleted);
    }
  } catch (const std::exception&) {
    stop_.store(true, std::memory_order_relaxed);
    set_stop_reason_if_active_(PipelineStopReason::kException);
  }
  queue_.close();
}

}  // namespace slam_stack::pipeline
