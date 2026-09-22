/**
 * @file PipelineRunner.hpp
 * @author Kshitij Sharma
 * @brief Orchestrates producer and consumer worker threads for the LiDAR replay pipeline.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <atomic>
#include <mutex>
#include <sophus/se3.hpp>
#include <thread>
#include <vector>

#include "kitti/DataLoader.hpp"
#include "kitti/DataTypes.hpp"
#include "odometry/Odometry.hpp"
#include "pipeline/BoundedQueue.hpp"
#include "pipeline/Consumer.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "pipeline/Producer.hpp"
#include "preprocessor/PreprocessorTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace slam_stack::pipeline {

/// @brief Coordinates producer/consumer execution for LiDAR replay.
class PipelineRunner {
 public:
  /// @brief Construct a pipeline runner.
  /// @param loader Data source used to load scans by index.
  /// @param clock Replay clock used for timestamp-aligned playback.
  /// @param param Pipeline configuration (queue capacity and index bounds).
  explicit PipelineRunner(slam_stack::data_loader::DataLoader& loader,
                          slam_stack::replay::ReplayClock& clock, PipelineParams pipeline_params,
                          const preprocessor::PreprocessorParams& preprocessor_params,
                          const odometry::OdometryParams& odometry_params);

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

  /// @brief Estimated poses, one per processed scan, in processing order.
  /// @pre Only safe to call after join() has returned.
  const std::vector<Sophus::SE3d>& trajectory() const;

  /// @brief World-frame points added to the map by each processed scan, in
  /// processing order (mapUpdates()[i] pairs with trajectory()[i]).
  /// @pre Only safe to call after join() has returned.
  const std::vector<std::vector<data_types::PointXYZ_I>>& mapUpdates() const;

  /// @brief Each scan's raw points in sensor-local frame, after preprocessing and
  /// deskewing but before Odometry's own downsampling (rawScans()[i] pairs with
  /// trajectory()[i]).
  /// @pre Only safe to call after join() has returned.
  const std::vector<std::vector<data_types::PointXYZ_I>>& rawScans() const;

  /// @brief Ensures the pipeline is stopped and resources are released.
  ~PipelineRunner();

 private:
  BoundedQueue<slam_stack::data_types::LidarScan>
      q_;  ///< Bounded handoff queue from producer to consumer.

  std::atomic_bool stop_;     ///< Stop flag checked by worker loops for cooperative cancellation.
  std::atomic_bool started_;  ///< Indicates whether worker threads were launched.
  mutable std::mutex stats_mutex_;  ///< Protects metrics updated by producer and consumer threads.
  PipelineStats stats_;             ///< Current instrumentation snapshot.

  Producer producer_;
  Consumer consumer_;

  std::thread producer_thread_;  ///< Background producer worker thread.
  std::thread consumer_thread_;  ///< Background consumer worker thread.
};
}  // namespace slam_stack::pipeline
