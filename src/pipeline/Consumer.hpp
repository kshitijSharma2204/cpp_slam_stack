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
#include "mapping/KeyframeStore.hpp"
#include "odometry/Odometry.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "preprocessor/Preprocessor.hpp"
#include "preprocessor/PreprocessorTypes.hpp"

namespace slam_stack::pipeline {

/// @brief Runs each queued scan through preprocess -> deskew (optional) -> odometry.
class Consumer {
 public:
  /// @brief Construct with the shared queue/stats state and filter/odometry config.
  Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
           PipelineStats& stats, const PipelineParams& pipeline_params,
           const preprocessor::PreprocessorParams& preprocessor_params,
           const odometry::OdometryParams& odometry_params);

  Consumer(const Consumer&) = delete;
  Consumer& operator=(const Consumer&) = delete;
  Consumer(Consumer&&) = delete;
  Consumer& operator=(Consumer&&) = delete;
  ~Consumer() = default;

  /// @brief Pop scans until the queue closes, processing each through the pipeline.
  void run();

  /// @brief Estimated poses, in scan order; only safe to read once run() has finished,
  /// since trajectory_ is written without locking while it runs.
  const std::vector<Sophus::SE3d>& trajectory() const;

  /// @brief World-frame points each scan added to the map; same precondition as
  /// trajectory(), and mapUpdates()[i] pairs with trajectory()[i]. Empty unless
  /// PipelineParams::record_map_updates is set.
  const std::vector<std::vector<data_types::PointXYZ_I>>& mapUpdates() const;

  /// @brief Each scan's raw sensor-local points, preserving the Velodyne's per-ring
  /// structure that mapUpdates() discards; same precondition as trajectory(). Empty
  /// unless PipelineParams::record_raw_scans is set.
  const std::vector<std::vector<data_types::PointXYZ_I>>& rawScans() const;

  /// @brief Selected keyframes; same precondition as trajectory(). Empty unless
  /// PipelineParams::record_keyframes is set.
  const std::vector<mapping::Keyframe>& keyframes() const;

 private:
  BoundedQueue<data_types::LidarScan>& queue_;  ///< Shared handoff queue from Producer.
  std::mutex& stats_mutex_;                     ///< Guards stats_, shared with Producer.
  PipelineStats& stats_;                        ///< Shared instrumentation counters.
  const PipelineParams params_;                 ///< Deskew and recording switches.
  preprocessor::Preprocessor preprocessor_;     ///< Invalid/range/voxel filtering.
  deskew::Deskew deskew_;                       ///< Motion-distortion correction.
  odometry::Odometry odometry_;                 ///< Scan-to-map pose estimation.
  mapping::KeyframeStore keyframe_store_;       ///< Sparse poses and scans for a back end.
  std::vector<Sophus::SE3d> trajectory_;        ///< Estimated poses, in scan order.
  std::vector<std::vector<data_types::PointXYZ_I>> map_updates_;  ///< Per-scan map insertions.
  std::vector<std::vector<data_types::PointXYZ_I>> raw_scans_;    ///< Per-scan raw points.
};

}  // namespace slam_stack::pipeline
