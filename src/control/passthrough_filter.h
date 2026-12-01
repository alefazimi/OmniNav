#pragma once

// Stage-1 placeholder: forwards the operator command untouched — no
// filtering at all. Lets the pipeline/app/publish plumbing come up and be
// tested end-to-end before SpeedLimiter (stage 2) or CbfQpFilter (stage 3)
// exist. Replaced by SpeedLimiter at stage 2.

#include "control/safety_filter.h"

namespace omninav {

class PassthroughFilter final : public SafetyFilter {
 public:
  FilterOutput filter(const FilterInput& in) override {
    FilterOutput out;
    out.u_body = in.u_des_body;
    out.diag.mode = FilterMode::kPassthrough;
    return out;
  }
};

} // namespace omninav
