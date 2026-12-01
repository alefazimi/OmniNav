#pragma once
// Monitor memory, logs and tick progress. A trip requests shutdown before resource exhaustion.
// Stall detection requires a running loop; a blocked loop needs an external supervisor.
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include "sim/io.h"

// ---------------------------------------------------------------------------
// Limits (all thresholds; change defaults only via this struct)
// ---------------------------------------------------------------------------
struct GuardLimits {
  double min_avail_gb    = 2.0;   // MemAvailable floor [GB] (freeze predictor, swap=0)
  double max_rss_gb      = 4.0;   // this-process RSS ceiling [GB]
  double max_logdir_gb   = 1.0;   // output directory total-size cap [GB]
  double stall_s         = 10.0;  // wall time [s] without sim-tick advance
  double check_interval_s = 1.0;  // minimum wall time [s] between samples (rate limit);
                                   // set to 0.0 in tests to disable
};

// ---------------------------------------------------------------------------
// One ~1 Hz sample written into the ring buffer
// ---------------------------------------------------------------------------
struct GuardSample {
  double  t_wall_s;     // seconds since guard construction [s]
  double  avail_gb;     // system MemAvailable [GB]; -1 if /proc unavailable
  double  rss_gb;       // this-process RSS [GB];    -1 if /proc unavailable
  double  logdir_gb;    // logdir total size [GB]
  double  cpu_pct;      // this-process CPU% since last sample; 0 on first
  int64_t tick;         // sim tick counter at sample time
  double  sim_time_s;   // sim time [s] at sample time
};

// ---------------------------------------------------------------------------
// Sampler — virtual seam: real /proc reader vs injected test fake
// ---------------------------------------------------------------------------
class Sampler {
 public:
  virtual ~Sampler() = default;
  virtual double availGb();                          // /proc/meminfo MemAvailable
  virtual double rssGb();                            // /proc/self/statm resident pages
  virtual double logdirGb(const std::string& dir);  // recursive stat-walk (no read)
  virtual double cpuPct();                           // utime+stime delta / wall delta
 private:
  // State for cpuPct() delta computation (member, not static, for per-instance isolation)
  double last_cpu_s_ = -1.0;
  std::chrono::steady_clock::time_point last_cpu_tp_;
};

// ---------------------------------------------------------------------------
// ResourceGuard
// ---------------------------------------------------------------------------
class ResourceGuard {
 public:
  // sampler: not owned; pass nullptr to use the built-in /proc Sampler.
  ResourceGuard(GuardLimits lim, std::string logdir, Sampler* sampler);

  // Call ~1 Hz from the sim loop. Self-rate-limits: no-op if wall time since
  // last call < lim.check_interval_s.  Returns false when tripped — caller
  // must break the loop and shut down cleanly. intentional_pause suppresses
  // only tick-stall detection; resource thresholds remain active. Resume
  // starts a fresh stall clock, never counting paused wall time.
  bool check(int64_t tick, double sim_time_s,
             const RobotState& last_state, const OperatorCmd& last_cmd,
             bool intentional_pause = false);

  bool               tripped()    const { return tripped_; }
  const std::string& reason()     const { return reason_;  }
  const std::string& reportPath() const { return report_path_; }

  // Write <logdir>/watchdog-<YYYYmmdd-HHMMSS>.log.
  // Returns the written path (empty string on I/O failure).
  // Called internally by check() on trip; also call from the signal path
  // (from the loop thread, not from the signal handler itself).
  std::string writeReport(const std::string& reason_str);

 private:
  static constexpr int kRingSamples = 30;  // ~30 s at 1 Hz

  GuardLimits  lim_;
  std::string  logdir_;
  Sampler*     sampler_;
  std::unique_ptr<Sampler> owned_;   // owns the Sampler when nullptr is passed

  bool        tripped_     = false;
  std::string reason_;
  std::string report_path_;

  // Ring buffer (circular write)
  std::array<GuardSample, kRingSamples> ring_{};
  int ring_head_  = 0;   // next write position
  int ring_count_ = 0;   // valid entries (capped at kRingSamples)

  // Rate-limiting
  using Clock = std::chrono::steady_clock;
  Clock::time_point start_tp_;
  Clock::time_point last_check_tp_;
  bool first_check_ = true;

  // Stall detection
  int64_t           last_tick_seen_    = 0;
  Clock::time_point last_tick_change_tp_;
  bool              stall_init_        = false;

  // Copies of the last sim state / command for the report
  RobotState  last_state_{};
  OperatorCmd last_cmd_{};
};
