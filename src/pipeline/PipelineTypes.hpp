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

#include "mapping/KeyframeStore.hpp"

namespace slam_stack::pipeline {

/// @brief Aggregated timing statistics for a pipeline stage.
struct StageTimingStats {
  std::size_t sample_count{0};        ///< Number of samples folded in.
  std::chrono::nanoseconds total{0};  ///< Sum of all sample durations.
  std::chrono::nanoseconds min{0};    ///< Smallest sample seen.
  std::chrono::nanoseconds max{0};    ///< Largest sample seen.
};

/// @brief Folds one duration sample into running count/total/min/max.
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
  kNotStarted,          ///< start() has not been called yet.
  kRunning,             ///< Producer/consumer threads are active.
  kCompleted,           ///< Ran to the end of the sequence normally.
  kStopRequested,       ///< request_stop() was called.
  kMetadataLoadFailed,  ///< DataLoader::loadSequenceMetadata() failed.
  kScanLoadFailed,      ///< A scan failed to load mid-run.
  kException,           ///< A worker thread threw.
};

/// @brief Snapshot of pipeline counters and latency statistics.
struct PipelineStats {
  StageTimingStats load_latency{};        ///< Producer's per-scan load timing.
  StageTimingStats queue_wait_latency{};  ///< Time spent waiting on the bounded queue.
  StageTimingStats process_latency{};     ///< Consumer's per-scan processing timing.
  std::size_t processed_scans{0};         ///< Scans fully processed so far.
  std::size_t load_failures{0};           ///< Scans that failed to load.
  PipelineStopReason stop_reason{PipelineStopReason::kNotStarted};  ///< Why the run stopped.
};

/// @brief Runtime configuration for PipelineRunner.
struct PipelineParams {
  /// @brief Builds pipeline parameters from the queue capacity and scan index bounds
  /// below (see their own comments for what each one means).
  PipelineParams(std::size_t cap, std::size_t s_ind, std::size_t e_ind)
      : capacity{cap}, start_index{s_ind}, end_index{e_ind} {}

  std::size_t capacity;     ///< Maximum number of scans buffered between producer and consumer.
  std::size_t start_index;  ///< Start index (inclusive) for replay.
  std::size_t end_index;  ///< End index (exclusive) for replay; 0 means process until sequence end.

  /// Motion-correct scans before odometry. Off by default: KITTI "_sync" scans are already
  /// motion-compensated, and Deskew's index-based timing assumes points in capture order,
  /// whereas KITTI stores them ring by ring. Enabling it on that data increases drift.
  bool enable_deskew{false};

  /// Keep every scan's points in memory for mapUpdates()/rawScans(). Off by default since
  /// both grow without bound over a drive; only consumers that replay them need these.
  bool record_map_updates{false};
  bool record_raw_scans{false};  ///< See record_map_updates.

  /// Keep sparse keyframes for a SLAM back end; memory grows with distance, not scan count.
  bool record_keyframes{false};
  mapping::KeyframeParams keyframe_params{};  ///< Used when record_keyframes is set.
};
}  // namespace slam_stack::pipeline