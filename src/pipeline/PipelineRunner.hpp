#pragma once

#include <chrono>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <thread>

#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "replay/ReplayClock.hpp"

namespace slam_stack::pipeline {

/// @brief Aggregated timing statistics for a pipeline stage.
struct StageTimingStats {
  std::size_t sample_count{0};
  std::chrono::nanoseconds total{0};
  std::chrono::nanoseconds min{0};
  std::chrono::nanoseconds max{0};
};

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
struct Params {
  /// @brief Construct pipeline parameters.
  /// @param cap Capacity of the inter-stage bounded queue.
  /// @param s_ind First scan index to process (inclusive).
  /// @param e_ind Last scan boundary to process (exclusive). Use 0 to indicate end-of-sequence.
  Params(std::size_t cap, std::size_t s_ind, std::size_t e_ind)
      : capacity{cap}, start_index{s_ind}, end_index{e_ind} {}
  std::size_t capacity;     ///< Maximum number of scans buffered between producer and consumer.
  std::size_t start_index;  ///< Start index (inclusive) for replay.
  std::size_t end_index;  ///< End index (exclusive) for replay; 0 means process until sequence end.
};

/// @brief Coordinates producer/consumer execution for LiDAR replay.
class PipelineRunner {
 public:
  /// @brief Construct a pipeline runner.
  /// @param loader Data source used to load scans by index.
  /// @param clock Replay clock used for timestamp-aligned playback.
  /// @param param Pipeline configuration (queue capacity and index bounds).
  explicit PipelineRunner(slam_stack::data_loader::DataLoader& loader,
                          slam_stack::replay::ReplayClock& clock, Params param);

  PipelineRunner(const PipelineRunner&) = delete;
  PipelineRunner& operator=(const PipelineRunner&) = delete;
  PipelineRunner(PipelineRunner&&) = delete;
  PipelineRunner& operator=(PipelineRunner&&) = delete;

  /// @brief Launch producer and consumer worker threads.
  void start();
  /// @brief Request cooperative shutdown of running workers.
  void request_stop();
  /// @brief Block until worker threads have finished execution.
  void join();
  /// @brief Return a thread-safe snapshot of current pipeline metrics.
  PipelineStats stats() const;

  /// @brief Ensures the pipeline is stopped and resources are released.
  ~PipelineRunner();

 private:
  /// @brief Producer loop that loads scans and pushes them into the queue.
  void run_producer_();
  /// @brief Consumer loop that pops scans and performs downstream handling.
  void run_consumer_();
  /// @brief Aggregate one latency observation into the supplied statistics bucket.
  static void update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample);
  /// @brief Update stop reason without clobbering an already terminal state.
  void set_stop_reason_if_active_(PipelineStopReason reason);

  Params param_;                                 ///< Immutable run configuration for this instance.
  slam_stack::data_loader::DataLoader& loader_;  ///< External loader used by producer thread.
  slam_stack::replay::ReplayClock& clock_;       ///< External replay clock shared with scheduler.

  BoundedQueue<slam_stack::data_types::LidarScan>
      q_;  ///< Bounded handoff queue from producer to consumer.

  std::atomic_bool stop_;     ///< Stop flag checked by worker loops for cooperative cancellation.
  std::atomic_bool started_;  ///< Indicates whether worker threads were launched.
  mutable std::mutex stats_mutex_;  ///< Protects metrics updated by producer and consumer threads.
  PipelineStats stats_;             ///< Current instrumentation snapshot.

  std::thread producer_;  ///< Background producer worker thread.
  std::thread consumer_;  ///< Background consumer worker thread.
};
}  // namespace slam_stack::pipeline
