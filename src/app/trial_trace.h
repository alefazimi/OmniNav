#pragma once
#include "app/jungle_clearance.h"
#include "core/params.h"
#include <cstdint>
#include <fstream>
#include <iomanip>

namespace omninav {
// Write only in evaluation mode. Each cumulative row can be cut at the exact
// observed simulation tick, independently of ROS delivery or launch shutdown.
class TrialTrace {
 public:
  TrialTrace(const std::string& path, const Params& p, const mjModel* m, const mjData* d)
      : clearance_(m, d, p.robot_half_x_m, p.robot_half_y_m), out_(path), x_(d->qpos[0]), y_(d->qpos[1]) {
    out_.exceptions(std::ios::badbit | std::ios::failbit);
    out_ << "# filter=" << p.filter << " dt_ns=" << std::llround(m->opt.timestep*1e9)
         << "\nstamp_ns,path_m,min_clearance_m,contact_samples\n" << std::setprecision(15);
    sample(d, 0);
  }
  void sample(const mjData* d, std::uint64_t contacts) {
    length_ += std::hypot(d->qpos[0]-x_, d->qpos[1]-y_);
    x_ = d->qpos[0]; y_ = d->qpos[1];
    out_ << std::llround(d->time*1e9) << ',' << length_ << ',' << clearance_.sample(d)
         << ',' << contacts << '\n';
    if (++rows_ % 100 == 1) out_.flush();
  }
 private:
  JungleClearance clearance_;
  std::ofstream out_;
  double x_, y_, length_ = 0;
  unsigned rows_ = 0;
};
} // namespace omninav