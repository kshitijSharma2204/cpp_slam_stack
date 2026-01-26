#include "replay/ReplayClock.hpp"

#include <chrono>
#include <stdexcept>

namespace slam_stack::replay {

using ns = std::chrono::nanoseconds;
using steady = std::chrono::steady_clock;

ReplayClock::ReplayClock(double speed) : speed_{speed} {
  if (speed <= 0.0) {
    throw std::invalid_argument("[Replay Clock] Speed must be greater than zero");
  }
}

void ReplayClock::start(ns replay_start) {
  started_ = true;
  paused_ = false;

  replay_start_ = replay_start;
  wall_start_ = steady::now();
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
  wall_start_ = steady::now();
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

ns ReplayClock::now() const {
  if (!started_) return ns{0};
  if (paused_) return replay_pause_;

  const auto wall_elapsed = steady::now() - wall_start_;
  const auto wall_ns = std::chrono::duration_cast<ns>(wall_elapsed);

  const long double scaled =
      static_cast<long double>(wall_ns.count()) * static_cast<long double>(speed_);
  const auto scaled_ns = static_cast<std::int64_t>(scaled);

  return replay_start_ + ns{scaled_ns};
}

void ReplayClock::rebase_to_current_now_() {
  const ns current = now();
  replay_start_ = current;
  wall_start_ = steady::now();
}
}  // namespace slam_stack::replay