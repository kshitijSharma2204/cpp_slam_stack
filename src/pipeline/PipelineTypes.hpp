/**
 * @file PipelineTypes.hpp
 * @author Kshitij Sharma
 * @brief Shared types for pipeline instrumentation, configuration, and stop-reason reporting.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <chrono>
#include <cstddef>

namespace slam_stack::pipeline {

/// @brief Aggregated timing statistics for a pipeline stage.
struct StageTimingStats {
  std::size_t sample_count{0};
  std::chrono::nanoseconds total{0};
  std::chrono::nanoseconds min{0};
  std::chrono::nanoseconds max{0};
};

inline void update_stage_timing(StageTimingStats& stats, std::chrono::nanoseconds sample) {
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

/// @brief Terminal status for a pipeline run.
enum class PipelineStopReason {
  kNotStarted,
  kRunning,
  kCompleted,
  kStopRequested,
  kMetadataLoadFailed,
  kScanLoadFailed,
  kException,
};

/// @brief Snapshot of pipeline counters and latency statistics.
struct PipelineStats {
  StageTimingStats load_latency{};
  StageTimingStats queue_wait_latency{};
  StageTimingStats process_latency{};
  std::size_t processed_scans{0};
  std::size_t load_failures{0};
  PipelineStopReason stop_reason{PipelineStopReason::kNotStarted};
};

/// @brief Runtime configuration for PipelineRunner.
struct PipelineParams {
  /// @brief Construct pipeline parameters.
  /// @param cap Capacity of the inter-stage bounded queue.
  /// @param s_ind First scan index to process (inclusive).
  /// @param e_ind Last scan boundary to process (exclusive). Use 0 to indicate end-of-sequence.
  PipelineParams(std::size_t cap, std::size_t s_ind, std::size_t e_ind)
      : capacity{cap}, start_index{s_ind}, end_index{e_ind} {}

  std::size_t capacity;     ///< Maximum number of scans buffered between producer and consumer.
  std::size_t start_index;  ///< Start index (inclusive) for replay.
  std::size_t end_index;  ///< End index (exclusive) for replay; 0 means process until sequence end.
};
}  // namespace slam_stack::pipeline