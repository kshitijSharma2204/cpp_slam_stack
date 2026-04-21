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

class Producer {
 public:
  Producer(data_loader::DataLoader& loader, replay::ReplayClock& clock,
           BoundedQueue<data_types::LidarScan>& queue, std::atomic_bool& stop,
           std::mutex& stats_mutex, PipelineStats& stats, PipelineParams params);

  Producer(const Producer&) = delete;
  Producer& operator=(const Producer&) = delete;
  Producer(Producer&&) = delete;
  Producer& operator=(Producer&&) = delete;
  ~Producer() = default;

  void run();

 private:
  /// @brief Aggregate one latency observation into the supplied statistics bucket.
  static void update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample);
  /// @brief Update stop reason without clobbering an already terminal state.
  void set_stop_reason_if_active_(PipelineStopReason reason);

  data_loader::DataLoader& loader_;
  replay::ReplayClock& clock_;
  BoundedQueue<data_types::LidarScan>& queue_;
  std::atomic_bool& stop_;
  std::mutex& stats_mutex_;
  PipelineStats& stats_;
  PipelineParams params_;
};

}  // namespace slam_stack::pipeline
