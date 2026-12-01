#pragma once

#include "bridge/ros2_bridge.h"
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace omninav {

struct VisualizationPacket {
  VisualizationTruth truth;
  std::optional<CamId> cam;
  std::vector<float> depth;
};

// Latest state + latest frame PER CAMERA: a busy stream cannot evict all other
// cameras. At most five pending packets. Copy pixels before taking the mutex;
// consumer removes the oldest timestamp and converts/publishes outside the lock.
class VisualizationQueue {
 public:
  void push(VisualizationPacket packet) {
    std::optional<VisualizationPacket> replaced;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (stopped_) return;
      const std::size_t slot = packet.cam ? 1 + static_cast<int>(*packet.cam) : 0;
      replaced.swap(slots_.at(slot));
      if (replaced) ++drops_;
      slots_[slot] = std::move(packet);
    }
    cv_.notify_one(); // replaced pixels freed outside the lock
  }

  std::optional<VisualizationPacket> pop() {
    std::unique_lock<std::mutex> lock(mu_);
    cv_.wait(lock, [&] { return stopped_ || oldest() != slots_.size(); });
    const auto slot = oldest();
    if (slot == slots_.size()) return std::nullopt;
    auto packet = std::move(slots_[slot]);
    slots_[slot].reset();
    return packet;
  }

  void requestStop() {
    { std::lock_guard<std::mutex> lock(mu_); stopped_ = true; }
    cv_.notify_all();
  }

  std::uint64_t dropCount() const {
    std::lock_guard<std::mutex> lock(mu_);
    return drops_;
  }

 private:
  std::size_t oldest() const { // called with mu_ held
    std::size_t out = slots_.size();
    for (std::size_t i = 0; i < slots_.size(); ++i) {
      if (slots_[i] && (out == slots_.size() ||
          slots_[i]->truth.planar.t_ns < slots_[out]->truth.planar.t_ns)) out = i;
    }
    return out;
  }
  std::array<std::optional<VisualizationPacket>, 1 + kNumCams> slots_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool stopped_{false};
  std::uint64_t drops_{0};
};

} // namespace omninav