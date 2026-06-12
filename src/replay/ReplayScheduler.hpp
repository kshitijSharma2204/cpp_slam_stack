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

  /// @brief
  /// @param timestamps dataset timestamps for each index
  /// @param clock replay clock used to query current replay time
  /// @param load_fn callback to load item i. Returns false on failure (scheduler should stop/fail).
  /// @param emit_fn callback invoked after successful load when item i is due.
  /// @param wait_fn callback used to wait for remaining time until next target.
  ReplayScheduler(const std::vector<ns>& timestamps, ReplayClock& clock, LoadFn load_fn,
                  EmitFn emit_fn, WaitFn wait_fn, ShouldStopFn should_stop_fn = {});

  ReplayScheduler(const ReplayScheduler&) = delete;
  ReplayScheduler& operator=(const ReplayScheduler&) = delete;
  ReplayScheduler(ReplayScheduler&&) = delete;
  ReplayScheduler& operator=(ReplayScheduler&&) = delete;

  ~ReplayScheduler() = default;

  /// @brief blocking replay loop. Emits from start index to end index.
  /// @param start_index
  /// @param end_index
  void run(std::size_t start_index = 0, std::size_t end_index = 0);

  /// @ brief Configure the maximum sleep time
  void set_wait_time(ns q) noexcept;

 private:
  ns target_time_rel_(std::size_t idx) const;
  const std::vector<ns>& timestamps_;
  ReplayClock& clock_;

  LoadFn load_fn_;
  EmitFn emit_fn_;
  WaitFn wait_fn_;
  ShouldStopFn should_stop_fn_;

  ns wait_time_;
};
}  // namespace slam_stack::replay
