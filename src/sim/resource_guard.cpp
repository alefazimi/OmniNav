#include "sim/resource_guard.h"
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

// ============================================================================
// Sampler — real /proc implementation
// ============================================================================

double Sampler::availGb() {
  std::ifstream f("/proc/meminfo");
  if (!f) return -1.0;
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("MemAvailable:", 0) == 0) {
      long long kb = 0;
      if (std::sscanf(line.c_str(), "MemAvailable: %lld kB", &kb) == 1) {
        return static_cast<double>(kb) / (1024.0 * 1024.0);  // kB -> GB
      }
    }
  }
  return -1.0;
}

double Sampler::rssGb() {
  std::ifstream f("/proc/self/statm");
  if (!f) return -1.0;
  long long size_pages = 0, rss_pages = 0;
  if (!(f >> size_pages >> rss_pages)) return -1.0;
  const long page = ::sysconf(_SC_PAGESIZE);
  if (page <= 0) return -1.0;
  return static_cast<double>(rss_pages) * static_cast<double>(page)
         / (1024.0 * 1024.0 * 1024.0);  // pages * bytes/page -> GB
}

// Recursive stat-walk (no file reads; just stat each entry for st_size).
static double dirSizeBytes(const std::string& path) {
  DIR* d = ::opendir(path.c_str());
  if (!d) return 0.0;
  double total = 0.0;
  struct dirent* e = nullptr;
  while ((e = ::readdir(d)) != nullptr) {
    if (e->d_name[0] == '.') continue;  // skip . and ..
    const std::string child = path + "/" + e->d_name;
    struct stat st{};
    if (::stat(child.c_str(), &st) != 0) continue;
    if (S_ISDIR(st.st_mode)) {
      total += dirSizeBytes(child);
    } else {
      total += static_cast<double>(st.st_size);
    }
  }
  ::closedir(d);
  return total;
}

double Sampler::logdirGb(const std::string& dir) {
  return dirSizeBytes(dir) / (1024.0 * 1024.0 * 1024.0);
}

// CPU%: (utime+stime delta) / wall_delta * 100.  Returns 0 on first call.
// Parses /proc/self/stat; uses rfind(')') to handle process names with spaces.
double Sampler::cpuPct() {
  std::ifstream f("/proc/self/stat");
  if (!f) return -1.0;
  std::string content;
  std::getline(f, content);

  // Find the closing ')' of the comm field — robust to spaces in process name.
  const auto pos = content.rfind(')');
  if (pos == std::string::npos) return -1.0;

  // Fields after ')': state ppid pgroup session tty_nr tpgid flags
  //                   minflt cminflt majflt cmajflt utime stime ...
  // Skip 11 tokens to reach utime (field 12 after ')'), stime (field 13).
  std::istringstream ss(content.substr(pos + 1));
  std::string tok;
  for (int i = 0; i < 11; ++i) {
    if (!(ss >> tok)) return -1.0;
  }
  long utime = 0, stime = 0;
  if (!(ss >> utime >> stime)) return -1.0;

  const long clk_tck = ::sysconf(_SC_CLK_TCK);
  if (clk_tck <= 0) return -1.0;
  const double cpu_s = static_cast<double>(utime + stime)
                       / static_cast<double>(clk_tck);
  const auto now = std::chrono::steady_clock::now();

  if (last_cpu_s_ < 0.0) {
    // First call: initialise state; report 0% (no prior sample to diff against).
    last_cpu_s_  = cpu_s;
    last_cpu_tp_ = now;
    return 0.0;
  }

  const double wall_delta =
      std::chrono::duration<double>(now - last_cpu_tp_).count();
  const double cpu_delta = cpu_s - last_cpu_s_;
  last_cpu_s_  = cpu_s;
  last_cpu_tp_ = now;

  if (wall_delta < 1e-9) return 0.0;
  return (cpu_delta / wall_delta) * 100.0;
}

// ============================================================================
// ResourceGuard
// ============================================================================

ResourceGuard::ResourceGuard(GuardLimits lim, std::string logdir, Sampler* sampler)
    : lim_(lim), logdir_(std::move(logdir)), sampler_(sampler) {
  if (!sampler_) {
    owned_   = std::make_unique<Sampler>();
    sampler_ = owned_.get();
  }
  start_tp_      = Clock::now();
  last_check_tp_ = start_tp_;
}

bool ResourceGuard::check(int64_t tick, double sim_time_s,
                          const RobotState& last_state, const OperatorCmd& last_cmd,
                          bool intentional_pause) {
  if (tripped_) return false;

  const auto now = Clock::now();
  // Do this even on rate-limited frames, so resume cannot inherit a stale
  // pre-pause timer. No synthetic tick changes and no resource-check bypass.
  if (intentional_pause) stall_init_ = false;

  // Rate limit — skip if called too soon after the previous check.
  if (!first_check_) {
    const double elapsed =
        std::chrono::duration<double>(now - last_check_tp_).count();
    if (elapsed < lim_.check_interval_s) return true;
  }
  first_check_   = false;
  last_check_tp_ = now;

  // Cache a copy of the sim state for the report.
  last_state_ = last_state;
  last_cmd_   = last_cmd;

  // Sample all metrics.
  GuardSample s{};
  s.t_wall_s   = std::chrono::duration<double>(now - start_tp_).count();
  s.avail_gb   = sampler_->availGb();
  s.rss_gb     = sampler_->rssGb();
  s.logdir_gb  = sampler_->logdirGb(logdir_);
  s.cpu_pct    = sampler_->cpuPct();
  s.tick       = tick;
  s.sim_time_s = sim_time_s;

  // Push into ring (circular overwrite).
  ring_[ring_head_] = s;
  ring_head_ = (ring_head_ + 1) % kRingSamples;
  if (ring_count_ < kRingSamples) ++ring_count_;

  // Stall detection: track when tick last changed.
  if (intentional_pause || !stall_init_) {
    last_tick_seen_      = tick;
    last_tick_change_tp_ = now;
    stall_init_          = !intentional_pause;
  } else if (tick != last_tick_seen_) {
    last_tick_seen_      = tick;
    last_tick_change_tp_ = now;
  }

  // Wall time since tick last advanced (0 on first call; meaningful on subsequent).
  const double stall_elapsed =
      std::chrono::duration<double>(now - last_tick_change_tp_).count();

  // Check trip conditions in priority order (spec: avail, rss, logdir, stall).
  // -1 values (unavailable) skip their threshold check (never trip on -1).
  std::string trip;
  if (s.avail_gb >= 0.0 && s.avail_gb < lim_.min_avail_gb) {
    trip = "MemAvailable " + std::to_string(s.avail_gb)
         + " GB < floor " + std::to_string(lim_.min_avail_gb) + " GB";
  } else if (s.rss_gb >= 0.0 && s.rss_gb > lim_.max_rss_gb) {
    trip = "RSS " + std::to_string(s.rss_gb)
         + " GB > ceiling " + std::to_string(lim_.max_rss_gb) + " GB";
  } else if (s.logdir_gb >= 0.0 && s.logdir_gb > lim_.max_logdir_gb) {
    trip = "logdir " + std::to_string(s.logdir_gb)
         + " GB > cap " + std::to_string(lim_.max_logdir_gb) + " GB";
  } else if (!intentional_pause && stall_elapsed > lim_.stall_s) {
    trip = "stall: tick=" + std::to_string(last_tick_seen_)
         + " unchanged for " + std::to_string(stall_elapsed) + " s"
         + " (limit " + std::to_string(lim_.stall_s) + " s)";
  }

  if (!trip.empty()) {
    tripped_     = true;
    reason_      = trip;
    report_path_ = writeReport(trip);
    return false;
  }
  return true;
}

std::string ResourceGuard::writeReport(const std::string& reason_str) {
  // Create logdir if it does not exist (ignore EEXIST).
  if (::mkdir(logdir_.c_str(), 0755) != 0 && errno != EEXIST) {
    std::fprintf(stderr, "ResourceGuard: cannot create logdir '%s': %s\n",
                 logdir_.c_str(), std::strerror(errno));
  }

  // Build timestamped filename using system_clock (report only — not physics).
  const auto now_sc = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now_sc);
  char ts[32];
  std::strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", std::localtime(&t));  // NOLINT
  const std::string path = logdir_ + "/watchdog-" + ts + ".log";

  FILE* fp = std::fopen(path.c_str(), "w");
  if (!fp) {
    std::fprintf(stderr, "ResourceGuard: cannot open report '%s': %s\n",
                 path.c_str(), std::strerror(errno));
    return "";
  }

  std::fprintf(fp, "=== ResourceGuard trip report ===\n");
  std::fprintf(fp, "Reason: %s\n\n", reason_str.c_str());

  std::fprintf(fp, "Limits:\n");
  std::fprintf(fp, "  min_avail_gb   = %.3f GB\n", lim_.min_avail_gb);
  std::fprintf(fp, "  max_rss_gb     = %.3f GB\n", lim_.max_rss_gb);
  std::fprintf(fp, "  max_logdir_gb  = %.3f GB\n", lim_.max_logdir_gb);
  std::fprintf(fp, "  stall_s        = %.3f s\n",  lim_.stall_s);

  // Ring samples — oldest first.
  std::fprintf(fp, "\nRing samples (%d/%d):\n", ring_count_, kRingSamples);
  std::fprintf(fp,
    "  t_wall_s   avail_gb    rss_gb  logdir_gb   cpu_pct  tick  sim_time_s\n");
  for (int i = 0; i < ring_count_; ++i) {
    // Oldest index: head advanced past it, so walk backwards from head.
    const int idx = (ring_head_ - ring_count_ + i + kRingSamples) % kRingSamples;
    const GuardSample& gs = ring_[idx];
    std::fprintf(fp,
      "  %9.3f  %9.3f  %9.3f  %9.3f  %8.1f  %4lld  %11.4f\n",
      gs.t_wall_s, gs.avail_gb, gs.rss_gb, gs.logdir_gb, gs.cpu_pct,
      static_cast<long long>(gs.tick), gs.sim_time_s);
  }

  // Last sim state.
  std::fprintf(fp, "\nLast RobotState (WORLD):\n");
  std::fprintf(fp, "  x=%.6f m  y=%.6f m  yaw=%.6f rad\n",
               last_state_.x_m, last_state_.y_m, last_state_.yaw_rad);
  std::fprintf(fp, "  vx=%.6f m/s  vy=%.6f m/s  yaw_rate=%.6f rad/s\n",
               last_state_.vx_mps, last_state_.vy_mps, last_state_.yaw_rate_radps);
  std::fprintf(fp, "  t_ns=%lld\n", static_cast<long long>(last_state_.t_ns));

  // Last operator command.
  std::fprintf(fp, "\nLast OperatorCmd (BODY):\n");
  std::fprintf(fp, "  vx=%.6f m/s  vy=%.6f m/s  wz=%.6f rad/s\n",
               last_cmd_.vx_mps, last_cmd_.vy_mps, last_cmd_.wz_radps);
  std::fprintf(fp, "  t_ns=%lld  seq=%llu\n",
               static_cast<long long>(last_cmd_.t_ns),
               static_cast<unsigned long long>(last_cmd_.seq));

  std::fclose(fp);
  return path;
}
