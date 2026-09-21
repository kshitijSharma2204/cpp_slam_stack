#pragma once

namespace slam_stack::odometry {
class AdaptiveThreshold {
 public:
  AdaptiveThreshold(float min_threshold);

  AdaptiveThreshold(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold& operator=(const AdaptiveThreshold&) = delete;
  AdaptiveThreshold(AdaptiveThreshold&&) = delete;
  AdaptiveThreshold& operator=(AdaptiveThreshold&&) = delete;
  ~AdaptiveThreshold() = default;

  float getThreshold();

  void update(float model_deviation);

 private:
  float min_threshold_{0.0};
  float sum_squared_deviations_{0.0};
  int count_{0};
};

}  // namespace slam_stack::odometry