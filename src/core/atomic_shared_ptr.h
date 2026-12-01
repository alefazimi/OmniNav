#pragma once

// C++17 atomic shared_ptr access: prevent accidental non-atomic reads or writes.

#include <atomic>
#include <memory>

namespace omninav {

template <typename T>
class AtomicSharedPtr {
 public:
  AtomicSharedPtr() = default;
  AtomicSharedPtr(const AtomicSharedPtr&) = delete;
  AtomicSharedPtr& operator=(const AtomicSharedPtr&) = delete;

  std::shared_ptr<T> load() const { return std::atomic_load(&p_); }
  void store(std::shared_ptr<T> v) { std::atomic_store(&p_, std::move(v)); }

 private:
  std::shared_ptr<T> p_;
};

} // namespace omninav
