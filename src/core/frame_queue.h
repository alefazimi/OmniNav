#pragma once

// Bounded callback-to-worker queue. On overflow drop the oldest frame, not the newest.

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace omninav {

template <typename T>
class FrameQueue {
 public:
  explicit FrameQueue(std::size_t capacity) : capacity_(capacity) {}

  // Non-blocking. Returns true if an old entry was overwritten (dropped).
  bool push(T&& item) {
    bool dropped = false;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (q_.size() >= capacity_) {
        q_.pop_front(); // overwrite-oldest
        ++drops_;
        dropped = true;
      }
      q_.push_back(std::move(item));
    }
    cv_.notify_one();
    return dropped;
  }

  // Blocks until an item is available or stop was requested.
  // Returns nullopt only when stopped AND drained (worker exits its loop).
  std::optional<T> pop() {
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait(lk, [this] { return !q_.empty() || stop_; });
    if (q_.empty()) return std::nullopt;
    T item = std::move(q_.front());
    q_.pop_front();
    return item;
  }

  // Wakes the worker; pop drains remaining items then returns nullopt.
  void requestStop() {
    {
      std::lock_guard<std::mutex> lk(mu_);
      stop_ = true;
    }
    cv_.notify_all();
  }

  std::uint64_t dropCount() const {
    std::lock_guard<std::mutex> lk(mu_);
    return drops_;
  }

 private:
  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::deque<T> q_;
  std::size_t capacity_;
  std::uint64_t drops_{0};
  bool stop_{false};
};

} // namespace omninav
