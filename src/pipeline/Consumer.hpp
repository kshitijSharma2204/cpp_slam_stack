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

  /// @brief World-frame points added to the map by each processed scan, in
  /// processing order (map_updates()[i] pairs with trajectory()[i]).
  /// @pre Same precondition as trajectory().
  const std::vector<std::vector<data_types::PointXYZ_I>>& mapUpdates() const;

  /// @brief Each scan's raw points in sensor-local frame, after preprocessing and
  /// deskewing but before Odometry's own downsampling - preserves the Velodyne's
  /// per-ring structure, unlike mapUpdates(). raw_scans()[i] pairs with trajectory()[i].
  /// @pre Same precondition as trajectory().
  const std::vector<std::vector<data_types::PointXYZ_I>>& rawScans() const;

 private:
  BoundedQueue<data_types::LidarScan>& queue_;
  std::mutex& stats_mutex_;
  PipelineStats& stats_;
  preprocessor::Preprocessor preprocessor_;
  deskew::Deskew deskew_;
  odometry::Odometry odometry_;
  std::vector<Sophus::SE3d> trajectory_;
  std::vector<std::vector<data_types::PointXYZ_I>> map_updates_;
  std::vector<std::vector<data_types::PointXYZ_I>> raw_scans_;
};

}  // namespace slam_stack::pipeline
