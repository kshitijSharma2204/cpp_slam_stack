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
#include <sophus/se3.hpp>
#include <vector>

#include "deskew/Deskew.hpp"
#include "kitti/DataTypes.hpp"
#include "odometry/Odometry.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "preprocessor/Preprocessor.hpp"
#include "preprocessor/PreprocessorTypes.hpp"

namespace slam_stack::pipeline {

class Consumer {
 public:
  Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
           PipelineStats& stats, const preprocessor::PreprocessorParams& preprocessor_params,
           const odometry::OdometryParams& odometry_params);

  Consumer(const Consumer&) = delete;
  Consumer& operator=(const Consumer&) = delete;
  Consumer(Consumer&&) = delete;
  Consumer& operator=(Consumer&&) = delete;
  ~Consumer() = default;

  void run();

  /// @brief Estimated poses, one per processed scan, in processing order.
  /// @pre Only safe to read once the consumer thread has finished (e.g. after
  /// PipelineRunner::join()) - trajectory_ is written without locking during run().
  const std::vector<Sophus::SE3d>& trajectory() const;

 private:
  BoundedQueue<data_types::LidarScan>& queue_;
  std::mutex& stats_mutex_;
  PipelineStats& stats_;
  preprocessor::Preprocessor preprocessor_;
  deskew::Deskew deskew_;
  odometry::Odometry odometry_;
  std::vector<Sophus::SE3d> trajectory_;
};

}  // namespace slam_stack::pipeline
