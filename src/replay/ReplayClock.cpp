#include "replay/ReplayClock.hpp"

#include <stdexcept>

namespace slam_stack::replay {

ReplayClock::ReplayClock(double speed) : speed_{speed} {
  if (speed <= 0.0) {
    throw std::invalid_argument("[Replay Clock] Speed must be greater than zero");
  }
}

void ReplayClock::start(std::chrono::nanoseconds replay_start) {
  started_ = true;
  paused_ = false;

  replay_start_ = replay_start;
  wall_start_ = std::chrono::steady_clock::now();
  replay_pause_ = replay_start;
}

void ReplayClock::pause() {
  if (!started_ || paused_) {
    return;
  }
  replay_pause_ = now();
  paused_ = true;
}

void ReplayClock::resume() {
  if (!started_ || !paused_) {
    return;
  }
  replay_start_ = replay_pause_;
  wall_start_ = std::chrono::steady_clock::now();
  paused_ = false;
}

void ReplayClock::set_speed(double speed) {
  if (speed <= 0.0) {
    throw std::invalid_argument("[Replay Clock] Speed must be greater than zero");
  }

  if (!started_) {
    speed_ = speed;
    return;
  }

  if (!paused_) {
    rebase_to_current_now_();
  }
  speed_ = speed;
}

std::chrono::nanoseconds ReplayClock::now() const {
  if (!started_) return std::chrono::nanoseconds{0};
  if (paused_) return replay_pause_;

  const auto wall_elapsed = std::chrono::steady_clock::now() - wall_start_;
  const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wall_elapsed);

  const long double scaled =
      static_cast<long double>(wall_ns.count()) * static_cast<long double>(speed_);
  const auto scaled_ns = static_cast<std::int64_t>(scaled);

  return replay_start_ + std::chrono::nanoseconds{scaled_ns};
}

void ReplayClock::rebase_to_current_now_() {
  const std::chrono::nanoseconds current = now();
  replay_start_ = current;
  wall_start_ = std::chrono::steady_clock::now();
}
}  // namespace slam_stack::replay