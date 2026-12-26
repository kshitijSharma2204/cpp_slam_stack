#include "pipeline/PipelineRunner.hpp"

namespace slam_stack::pipeline {
PipelineRunner::PipelineRunner(slam_stack::data_loader::DataLoader& loader,
                               slam_stack::replay::ReplayClock& clock,
                               PipelineParams pipeline_params,
                               const preprocessor::PreprocessorParams& preprocessor_params,
                               const odometry::OdometryParams& odometry_params)
    : q_{pipeline_params.capacity},
      stop_{false},
      started_{false},
      producer_{loader, clock, q_, stop_, stats_mutex_, stats_, pipeline_params},
      consumer_{q_, stats_mutex_, stats_, pipeline_params, preprocessor_params, odometry_params} {}

PipelineRunner::~PipelineRunner() {
  request_stop();
  join();
}

void PipelineRunner::start() {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return;
  }
  {
    std::scoped_lock s_lock{stats_mutex_};
    stats_.stop_reason = PipelineStopReason::kRunning;
  }
  consumer_thread_ = std::thread(&Consumer::run, &consumer_);
  producer_thread_ = std::thread(&Producer::run, &producer_);
}

void PipelineRunner::request_stop() {
  stop_.store(true, std::memory_order_relaxed);
  {
    std::scoped_lock s_lock{stats_mutex_};
    if (stats_.stop_reason == PipelineStopReason::kNotStarted ||
        stats_.stop_reason == PipelineStopReason::kRunning) {
      stats_.stop_reason = PipelineStopReason::kStopRequested;
    }
  }
  q_.close();
}

void PipelineRunner::join() {
  if (producer_thread_.joinable()) {
    producer_thread_.join();
  }
  if (consumer_thread_.joinable()) {
    consumer_thread_.join();
  }
}

PipelineStats PipelineRunner::stats() const {
  std::scoped_lock s_lock{stats_mutex_};
  return stats_;
}

const std::vector<Sophus::SE3d>& PipelineRunner::trajectory() const {
  return consumer_.trajectory();
}

const std::vector<std::vector<data_types::PointXYZ_I>>& PipelineRunner::mapUpdates() const {
  return consumer_.mapUpdates();
}

const std::vector<std::vector<data_types::PointXYZ_I>>& PipelineRunner::rawScans() const {
  return consumer_.rawScans();
}

const std::vector<mapping::Keyframe>& PipelineRunner::keyframes() const {
  return consumer_.keyframes();
}
}  // namespace slam_stack::pipeline
