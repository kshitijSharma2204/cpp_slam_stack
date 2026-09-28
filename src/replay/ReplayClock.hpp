/**
 * @file ReplayClock.hpp
 * @author Kshitij Sharma
 * @brief Contains a way to simulate replay of sensor data stream with the similar frame rate as
 * original
 * @version 0.1
 * @date 2026-01-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <chrono>

namespace slam_stack::replay {

/// @brief Virtual Clock for deterministic replay
class ReplayClock {
 public:
  /// @param speed Replay speed factor. 1.0 = real-time, 2.0 = twice as fast, 0.5 = half speed.
  /// Must be > 0.
  explicit ReplayClock(double speed = 1.0);

  ReplayClock(const ReplayClock& r_clock) = delete;
  ReplayClock& operator=(const ReplayClock& r_clock) = delete;
  ReplayClock(ReplayClock&& r_clock) = delete;
  ReplayClock& operator=(ReplayClock&& r_clock) = delete;

  ~ReplayClock() = default;

  ///  @brief Start the clock from a given replay time origin.
  ///  @param replay_start Replay time at start (often the dataset's first timestamp or 0).
  void start(std::chrono::nanoseconds replay_start_time = std::chrono::nanoseconds{0});

  /// @brief Pause time progression. now() becomes constant while paused.
  void pause();

  /// @brief Resume time progression from the paused replay time.
  void resume();

  /// @brief Sets a new speed factor (> 0); if already running, now() keeps moving
  /// continuously through the change instead of jumping.
  void set_speed(double speed);

  /// @brief Current replay time in nanoseconds.
  std::chrono::nanoseconds now() const;

 private:
  /// @brief Updates (wall_start_, replay_start_) so that now() stays continuous across speed
  /// changes.
  void rebase_to_current_now_();

  double speed_{1.0};    ///< Current replay speed factor.
  bool started_{false};  ///< Set once start() has been called.
  bool paused_{false};   ///< True between pause() and resume().

  std::chrono::steady_clock::time_point wall_start_{};  ///< Wall time now() is based from.
  std::chrono::nanoseconds replay_start_{0};            ///< Replay time at wall_start_.
  std::chrono::nanoseconds replay_pause_{0};            ///< Replay time when paused.
};

}  // namespace slam_stack::replay