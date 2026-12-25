#include "pipeline/Consumer.hpp"

#include <utility>

#include "deskew/Deskew.hpp"

namespace slam_stack::pipeline {

Consumer::Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
                   PipelineStats& stats, const PipelineParams& pipeline_params,
                   const preprocessor::PreprocessorParams& preprocessor_params,
                   const odometry::OdometryParams& odometry_params)
    : queue_{queue},
      stats_mutex_{stats_mutex},
      stats_{stats},
      params_{pipeline_params},
      preprocessor_{preprocessor_params},
      odometry_{odometry_params.voxel_size, odometry_params.max_range,
               odometry_params.min_threshold},
      keyframe_store_{pipeline_params.keyframe_params} {}

void Consumer::run() {
  data_types::LidarScan scan;

  while (queue_.pop(scan)) {
    const auto process_start = std::chrono::steady_clock::now();
    data_types::LidarScan preprocessed_scan = preprocessor_.preprocess(std::move(scan));
    if (params_.enable_deskew) {
      deskew_.deskew(preprocessed_scan);
    }
    if (params_.record_raw_scans) {
      raw_scans_.push_back(preprocessed_scan.points);
    }
    odometry_.processScan(std::move(preprocessed_scan));
    trajectory_.push_back(odometry_.getCurrentPose());
    if (params_.record_keyframes) {
      keyframe_store_.maybeAdd(trajectory_.size() - 1, trajectory_.back(),
                               odometry_.getLastMapPoints());
    }
    if (params_.record_map_updates) {
      map_updates_.push_back(odometry_.getLastMapPoints());
    }
    const auto process_end = std::chrono::steady_clock::now();

    std::scoped_lock s_lock{stats_mutex_};
    update_stage_timing(
        stats_.process_latency,
        std::chrono::duration_cast<std::chrono::nanoseconds>(process_end - process_start));
    stats_.processed_scans++;
  }
}

const std::vector<Sophus::SE3d>& Consumer::trajectory() const { return trajectory_; }

const std::vector<std::vector<data_types::PointXYZ_I>>& Consumer::mapUpdates() const {
  return map_updates_;
}

const std::vector<std::vector<data_types::PointXYZ_I>>& Consumer::rawScans() const {
  return raw_scans_;
}

const std::vector<mapping::Keyframe>& Consumer::keyframes() const {
  return keyframe_store_.keyframes();
}

}  // namespace slam_stack::pipeline
