#pragma once

#include <mutex>

#include "kitti/DataTypes.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/PipelineTypes.hpp"

namespace slam_stack::pipeline {

class Consumer {
 public:
  Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
           PipelineStats& stats);

  Consumer(const Consumer&) = delete;
  Consumer& operator=(const Consumer&) = delete;
  Consumer(Consumer&&) = delete;
  Consumer& operator=(Consumer&&) = delete;
  ~Consumer() = default;

  void run();

 private:
  static void update_stage_timing_(StageTimingStats& stats, std::chrono::nanoseconds sample);

  BoundedQueue<data_types::LidarScan>& queue_;
  std::mutex& stats_mutex_;
  PipelineStats& stats_;
};

}  // namespace slam_stack::pipeline
