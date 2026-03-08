#pragma once

#include <atomic>
#include <cstddef>
#include <thread>

#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "replay/ReplayClock.hpp"

namespace slam_stack::pipeline {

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

  /// @brief Ensures the pipeline is stopped and resources are released.
  ~PipelineRunner();

 private:
  /// @brief Producer loop that loads scans and pushes them into the queue.
  void run_producer_();
  /// @brief Consumer loop that pops scans and performs downstream handling.
  void run_consumer_();

  Params param_;                                 ///< Immutable run configuration for this instance.
  slam_stack::data_loader::DataLoader& loader_;  ///< External loader used by producer thread.
  slam_stack::replay::ReplayClock& clock_;       ///< External replay clock shared with scheduler.

  BoundedQueue<slam_stack::data_types::LidarScan>
      q_;  ///< Bounded handoff queue from producer to consumer.

  std::atomic_bool stop_;     ///< Stop flag checked by worker loops for cooperative cancellation.
  std::atomic_bool started_;  ///< Indicates whether worker threads were launched.
  std::atomic<std::size_t> processed_count_;  ///< Count of lidar scans that were processed

  std::thread producer_;  ///< Background producer worker thread.
  std::thread consumer_;  ///< Background consumer worker thread.
};
}  // namespace slam_stack::pipeline
