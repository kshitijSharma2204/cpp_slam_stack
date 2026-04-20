#include "pipeline/PipelineRunner.hpp"

namespace slam_stack::pipeline {
PipelineRunner::PipelineRunner(slam_stack::data_loader::DataLoader& loader,
                               slam_stack::replay::ReplayClock& clock, PipelineParams param)
    : q_{param.capacity},
      stop_{false},
      started_{false},
      producer_{loader, clock, q_, stop_, stats_mutex_, stats_, param},
      consumer_{q_, stats_mutex_, stats_} {}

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
}  // namespace slam_stack::pipeline
