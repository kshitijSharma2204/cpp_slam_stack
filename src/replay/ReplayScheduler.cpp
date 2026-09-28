#include "replay/ReplayScheduler.hpp"

#include <algorithm>
#include <stdexcept>

#include "replay/ReplayClock.hpp"

namespace slam_stack::replay {

ReplayScheduler::ReplayScheduler(const std::vector<ns>& timestamps, ReplayClock& clock,
                                 LoadFn load_fn, EmitFn emit_fn, WaitFn wait_fn,
                                 ShouldStopFn should_stop_fn)
    : timestamps_{timestamps},
      clock_{clock},
      load_fn_{std::move(load_fn)},
      emit_fn_{std::move(emit_fn)},
      wait_fn_{std::move(wait_fn)},
      should_stop_fn_{std::move(should_stop_fn)},
      wait_time_{std::chrono::microseconds{200}} {
  if (timestamps_.empty()) {
    throw std::invalid_argument("[ReplayScheduler] timestamps must not be empty");
  }
  if (!load_fn_ || !emit_fn_ || !wait_fn_) {
    throw std::invalid_argument("[ReplayScheduler] callbacks must be set");
  }
  if (wait_time_.count() <= 0) {
    throw std::invalid_argument("[ReplayScheduler] wait time must be > 0");
  }
}

ReplayScheduler::ns ReplayScheduler::target_time_rel_(std::size_t idx) const {
  return timestamps_.at(idx) - timestamps_.front();
}

void ReplayScheduler::run(std::size_t start_index, std::size_t end_index) {
  if (timestamps_.empty()) {
    return;
  }

  const std::size_t n = timestamps_.size();

  if (start_index >= n) {
    throw std::out_of_range("[Replay Scheduler] start_index out of range");
  }
  if (end_index == 0) {
    end_index = n;
  }
  if (end_index > n || end_index < start_index) {
    throw std::out_of_range("[Replay Scheduler] end_index out of range");
  }

  clock_.start(ns{0});

  for (std::size_t i = start_index; i < end_index; ++i) {
    if (should_stop_fn_ && should_stop_fn_()) {
      break;
    }

    const ns target = target_time_rel_(i);

    // Sleep in wait_time_ slices, not the full remaining gap, so should_stop_fn_ is
    // rechecked periodically instead of oversleeping past a stop request.
    while (!(should_stop_fn_ && should_stop_fn_()) && clock_.now() < target) {
      const ns now = clock_.now();
      const ns remaining = target - now;

      const ns slice = (remaining > wait_time_) ? wait_time_ : remaining;
      if (slice.count() > 0) {
        wait_fn_(slice);
      } else {
        break;
      }
    }

    if (should_stop_fn_ && should_stop_fn_()) {
      break;
    }
    if (!load_fn_(i)) {
      throw std::runtime_error("[Replay Scheduler] load_fn failed at index " + std::to_string(i));
    }

    emit_fn_(i, timestamps_[i]);
  }
}

void ReplayScheduler::set_wait_time(ns q) noexcept { wait_time_ = q; }

}  // namespace slam_stack::replay
