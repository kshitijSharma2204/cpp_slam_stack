/**
 * @file Consumer.hpp
 * @author Kshitij Sharma
 * @brief Consumer worker that pops LiDAR scans from the bounded queue and processes them.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <mutex>

#include "kitti/DataTypes.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "preprocessor/Preprocessor.hpp"
#include "preprocessor/PreprocessorTypes.hpp"

namespace slam_stack::pipeline {

class Consumer {
 public:
  Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
           PipelineStats& stats, const preprocessor::PreprocessorParams& preprocessor_params);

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
  preprocessor::Preprocessor preprocessor_;
};

}  // namespace slam_stack::pipeline
