/**
 * @file BoundedQueue.hpp
 * @author Kshitij Sharma
 * @brief Thread-safe, capacity-bounded queue for inter-stage data handoff.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <stdexcept>

namespace slam_stack::pipeline {
template <class T>
class BoundedQueue {
 public:
  /// @brief Construct a bounded queue with fixed maximum capacity.
  /// @param capacity Maximum number of items that can be stored at once.
  explicit BoundedQueue(std::size_t capacity);

  /// @brief Push an item into the queue.
  /// @details If the queue is full, this call may block until space is available or the queue
  /// is closed.
  /// @param item Item to enqueue.
  /// @return true if the item was pushed, false if the queue was closed.
  bool push(T item);

  /// @brief Pop one item from the queue.
  /// @details If the queue is empty, this call may block until an item is available or the queue
  /// is closed.
  /// @param out Output reference that receives the popped item on success.
  /// @return true if an item was popped, false if the queue is closed and empty.
  bool pop(T& out);

  /// @brief Close the queue.
  /// @details Unblocks waiting producers/consumers and prevents further successful pushes.
  void close();

  /// @brief Check whether the queue has been closed.
  /// @return true if close() has been called, false otherwise.
  bool closed() const;

  /// @brief Get the current number of queued items.
  /// @return Current queue size.
  std::size_t size() const;

  /// @brief Get the queue's maximum capacity.
  /// @return Configured queue capacity.
  std::size_t capacity() const;

 private:
  const std::size_t capacity_;            ///< Maximum number of elements allowed in the queue.
  mutable std::mutex queue_mutex_;        ///< Mutex protecting queue state shared across threads.
  std::condition_variable not_empty_cv_;  ///< Signals that queue has at least one item.
  std::condition_variable not_full_cv_;   ///< Signals that queue has free capacity.
  std::deque<T> dq_;  ///< Underlying container storing queued items in FIFO order.
  bool closed_;       ///< Closure flag indicating no further pushes should succeed.
};

template <class T>
BoundedQueue<T>::BoundedQueue(std::size_t capacity) : capacity_{capacity}, closed_{false} {
  if (capacity_ == 0) {
    throw std::invalid_argument("BoundedQueue capacity must be greater than zero");
  }
}

template <class T>
bool BoundedQueue<T>::push(T item) {
  std::unique_lock u_lock{queue_mutex_};
  not_full_cv_.wait(u_lock, [&]() { return closed_ || dq_.size() < capacity_; });
  if (closed_) {
    return false;
  }

  dq_.push_back(std::move(item));
  not_empty_cv_.notify_one();
  return true;
}

template <class T>
bool BoundedQueue<T>::pop(T& out) {
  std::unique_lock u_lock{queue_mutex_};
  not_empty_cv_.wait(u_lock, [&]() { return closed_ || !dq_.empty(); });

  if (dq_.empty()) {
    return false;
  }

  out = std::move(dq_.front());
  dq_.pop_front();

  not_full_cv_.notify_one();
  return true;
}

template <class T>
void BoundedQueue<T>::close() {
  std::scoped_lock s_lock{queue_mutex_};
  closed_ = true;
  not_empty_cv_.notify_all();
  not_full_cv_.notify_all();
}

template <class T>
bool BoundedQueue<T>::closed() const {
  std::scoped_lock s_lock{queue_mutex_};
  return closed_;
}

template <class T>
std::size_t BoundedQueue<T>::size() const {
  std::scoped_lock s_lock{queue_mutex_};
  return dq_.size();
}

template <class T>
std::size_t BoundedQueue<T>::capacity() const {
  return capacity_;
}

}  // namespace slam_stack::pipeline