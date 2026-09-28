/**
 * @file Producer.hpp
 * @author Kshitij Sharma
 * @brief Producer worker that loads LiDAR scans from disk and pushes them into the bounded queue.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <atomic>
#include <mutex>

#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace slam_stack::pipeline {

/// @brief Loads scans in timestamp-paced order and pushes them onto the shared queue.
class Producer {
 public:
  /// @brief Construct with the shared loader, clock, queue, and stop/stats state.
  Producer(data_loader::DataLoader& loader, replay::ReplayClock& clock,
           BoundedQueue<data_types::LidarScan>& queue, std::atomic_bool& stop,
           std::mutex& stats_mutex, PipelineStats& stats, PipelineParams params);

  Producer(const Producer&) = delete;
  Producer& operator=(const Producer&) = delete;
  Producer(Producer&&) = delete;
  Producer& operator=(Producer&&) = delete;
  ~Producer() = default;

  /// @brief Load metadata, then push scans onto the queue at their original pacing.
  void run();

 private:
  /// @brief Update stop reason without clobbering an already terminal state.
  void set_stop_reason_if_active_(PipelineStopReason reason);

  data_loader::DataLoader& loader_;             ///< Source of scan metadata and data.
  replay::ReplayClock& clock_;                  ///< Paces scan release by capture time.
  BoundedQueue<data_types::LidarScan>& queue_;  ///< Shared handoff queue to Consumer.
  std::atomic_bool& stop_;                      ///< Shared cooperative-cancellation flag.
  std::mutex& stats_mutex_;                     ///< Guards stats_, shared with Consumer.
  PipelineStats& stats_;                        ///< Shared instrumentation counters.
  PipelineParams params_;                       ///< Queue capacity and scan index bounds.
};

}  // namespace slam_stack::pipeline
