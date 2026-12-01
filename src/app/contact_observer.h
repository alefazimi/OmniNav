#pragma once
#include <mujoco/mujoco.h>
#include <cstdint>

namespace omninav {

// Evaluation output only. Count physics samples with any non-floor contact
// between a world geom and a robot geom, not individual contact pairs.
class ContactObserver {
 public:
  explicit ContactObserver(const mjModel* m) : floor_(mj_name2id(m, mjOBJ_GEOM, "floor")) {}
  void sample(const mjModel* m, const mjData* d) {
    for (int i = 0; i < d->ncon; ++i) {
      const int a = d->contact[i].geom[0], b = d->contact[i].geom[1];
      if (a == floor_ || b == floor_) continue;
      if ((m->geom_bodyid[a] == 0) != (m->geom_bodyid[b] == 0)) {
        ++samples_;
        break;
      }
    }
  }
  std::uint64_t samples() const { return samples_; }
 private:
  int floor_;
  std::uint64_t samples_ = 0;
};

} // namespace omninav