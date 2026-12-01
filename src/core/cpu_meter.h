#pragma once

// Wall and CPU clocks are diagnostic only; control uses message timestamps.

#include "core/types.h"

#include <time.h>

namespace omninav {

inline TimeNs steadyNowNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<TimeNs>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

// Wall-clock section timer. Starts at construction; restart() to reuse.
class StopwatchNs {
 public:
  StopwatchNs() : start_(steadyNowNs()) {}
  void restart() { start_ = steadyNowNs(); }
  TimeNs startNs() const { return start_; }
  TimeNs elapsedNs() const { return steadyNowNs() - start_; }
  double elapsedUs() const { return static_cast<double>(elapsedNs()) / 1e3; }
  double elapsedMs() const { return static_cast<double>(elapsedNs()) / 1e6; }

 private:
  TimeNs start_;
};

// CPU time / elapsed wall time since the last sample; the first sample returns a negative sentinel.
// Sample a thread clock on the same thread each time.
class CpuMeter {
 public:
  explicit CpuMeter(clockid_t clock) : clock_(clock) {}

  double sample() {
    const TimeNs cpu = clockNowNs(clock_);
    const TimeNs wall = steadyNowNs();
    if (last_wall_ < 0) {
      last_cpu_ = cpu;
      last_wall_ = wall;
      return -1.0;
    }
    const TimeNs d_wall = wall - last_wall_;
    const double frac =
        d_wall > 0 ? static_cast<double>(cpu - last_cpu_) /
                         static_cast<double>(d_wall)
                   : -1.0;
    last_cpu_ = cpu;
    last_wall_ = wall;
    return frac;
  }

 private:
  static TimeNs clockNowNs(clockid_t c) {
    timespec ts{};
    clock_gettime(c, &ts);
    return static_cast<TimeNs>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
  }

  clockid_t clock_;
  TimeNs last_cpu_{-1};
  TimeNs last_wall_{-1};
};

inline CpuMeter makeThreadCpuMeter() {
  return CpuMeter(CLOCK_THREAD_CPUTIME_ID);
}
inline CpuMeter makeProcessCpuMeter() {
  return CpuMeter(CLOCK_PROCESS_CPUTIME_ID);
}

} // namespace omninav
