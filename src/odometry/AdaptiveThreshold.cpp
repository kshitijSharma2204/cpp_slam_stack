#include "odometry/AdaptiveThreshold.hpp"

#include <cmath>

namespace slam_stack::odometry {
AdaptiveThreshold::AdaptiveThreshold(float min_threshold, float initial_sigma)
    : min_threshold_{min_threshold},
      sum_squared_deviations_{initial_sigma * initial_sigma},
      count_{1} {}

float AdaptiveThreshold::getThreshold() {
  return 3 * std::sqrt(this->sum_squared_deviations_ / count_);
}

void AdaptiveThreshold::update(float model_deviation) {
  if (model_deviation > this->min_threshold_) {
    this->sum_squared_deviations_ += model_deviation * model_deviation;
    this->count_ += 1;
  }
}

}  // namespace slam_stack::odometry