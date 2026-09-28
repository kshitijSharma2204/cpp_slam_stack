/**
 * @file ReplayScheduler.hpp
 * @author Kshitij Sharma
 * @brief Time-correct scan emitter that enforces deterministic replay ordering against a ReplayClock.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <vector>

namespace slam_stack::replay {

/// @brief forward declare the replay clock
class ReplayClock;

/// @brief time-correct scan emitter for dataset replay
class ReplayScheduler {
 public:
  using ns = std::chrono::nanoseconds;

  /// @brief load the item at index i (e.g. call DataLoader::loadLidarScan(i) and stash it)
  using LoadFn = std::function<bool(std::size_t idx)>;

  /// @brief emit the item at index i downstream (timestamp is the dataset timestamp for i)
  using EmitFn = std::function<void(std::size_t idx, ns timestamp)>;

  /// @brief wait strategy
  using WaitFn = std::function<void(ns duration)>;

  /// @brief should stop
  using ShouldStopFn = std::function<bool()>;

  /// @brief Builds a scheduler over these per-index timestamps, calling load_fn then
  /// emit_fn when each index comes due, and wait_fn to sleep until then.
  ReplayScheduler(const std::vector<ns>& timestamps, ReplayClock& clock, LoadFn load_fn,
                  EmitFn emit_fn, WaitFn wait_fn, ShouldStopFn should_stop_fn = {});

  ReplayScheduler(const ReplayScheduler&) = delete;
  ReplayScheduler& operator=(const ReplayScheduler&) = delete;
  ReplayScheduler(ReplayScheduler&&) = delete;
  ReplayScheduler& operator=(ReplayScheduler&&) = delete;

  ~ReplayScheduler() = default;

  /// @brief Blocks while replaying from start_index up to (but not including) end_index.
  void run(std::size_t start_index = 0, std::size_t end_index = 0);

  /// @brief Configure the maximum sleep time.
  void set_wait_time(ns q) noexcept;

 private:
  /// @brief Target replay time for index idx, relative to the first timestamp.
  ns target_time_rel_(std::size_t idx) const;

  const std::vector<ns>& timestamps_;  ///< Dataset timestamps for each index.
  ReplayClock& clock_;                 ///< Clock queried for current replay time.

  LoadFn load_fn_;                ///< Loads the item at an index.
  EmitFn emit_fn_;                ///< Emits a loaded item downstream.
  WaitFn wait_fn_;                ///< Sleeps for a given duration.
  ShouldStopFn should_stop_fn_;   ///< Optional early-exit check.

  ns wait_time_;  ///< Max slice slept per wait_fn_ call, for should_stop_fn_ responsiveness.
};
}  // namespace slam_stack::replay
