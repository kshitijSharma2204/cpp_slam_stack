#include "pipeline/Consumer.hpp"

#include "deskew/Deskew.hpp"

namespace slam_stack::pipeline {

Consumer::Consumer(BoundedQueue<data_types::LidarScan>& queue, std::mutex& stats_mutex,
                   PipelineStats& stats,
                   const preprocessor::PreprocessorParams& preprocessor_params,
                   const odometry::OdometryParams& odometry_params)
    : queue_{queue},
      stats_mutex_{stats_mutex},
      stats_{stats},
      preprocessor_{preprocessor_params},
      odometry_{odometry_params.voxel_size, odometry_params.max_range,
               odometry_params.min_threshold} {}

void Consumer::run() {
  data_types::LidarScan scan;

  while (queue_.pop(scan)) {
    const auto process_start = std::chrono::steady_clock::now();
    data_types::LidarScan preprocessed_scan = preprocessor_.preprocess(std::move(scan));
    deskew_.deskew(preprocessed_scan);
    odometry_.processScan(preprocessed_scan);
    trajectory_.push_back(odometry_.getCurrentPose());
    map_updates_.push_back(odometry_.getLastMapPoints());
    raw_scans_.push_back(preprocessed_scan.points);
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

}  // namespace slam_stack::pipeline
