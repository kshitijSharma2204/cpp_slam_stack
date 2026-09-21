#include "odometry/AdaptiveThreshold.hpp"

#include <cmath>

namespace slam_stack::odometry {
AdaptiveThreshold::AdaptiveThreshold(float min_threshold) : min_threshold_{min_threshold} {}

float AdaptiveThreshold::getThreshold() {
  if (this->count_ == 0) {
    return this->min_threshold_;
  }

  return 3 * std::sqrt(this->sum_squared_deviations_ / count_);
}

void AdaptiveThreshold::update(float model_deviation) {
  if (model_deviation > this->min_threshold_) {
    this->sum_squared_deviations_ += model_deviation * model_deviation;
    this->count_ += 1;
  }
}

}  // namespace slam_stack::odometry