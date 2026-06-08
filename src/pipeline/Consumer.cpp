#include "pipeline/Consumer.hpp"

namespace slam_stack::pipeline {

Consumer::Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
                   PipelineStats& stats,
                   const preprocessor::PreprocessorParams& preprocessor_params)
    : queue_{queue}, stats_mutex_{stats_mutex}, stats_{stats}, preprocessor_{preprocessor_params} {}

void Consumer::update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample) {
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

void Consumer::run() {
  data_types::LidarScan scan;

  while (queue_.pop(scan)) {
    const auto process_start = std::chrono::steady_clock::now();
    preprocessor_.preprocess(std::move(scan));
    const auto process_end = std::chrono::steady_clock::now();

    std::scoped_lock s_lock{stats_mutex_};
    update_stage_timing_(
        stats_.process_latency,
        std::chrono::duration_cast<std::chrono::nanoseconds>(process_end - process_start));
    stats_.processed_scans++;
  }
}

}  // namespace slam_stack::pipeline
