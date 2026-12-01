#pragma once

// Shape operator intent before filtering; never slew the safety filter's output.

#include "core/params.h"
#include "core/types.h"

namespace omninav {

// Facts of the tick, assembled by app/ (this module must not see api.h).
struct StageContext {
  TimeNs now_ns{0};       // tick time = state message header timestamp [ns]
  double dt_s{0.0};       // since previous tick [s]; filled by the pipeline
  Twist2 u_raw_body;      // latest operator command, BODY frame
  TimeNs cmd_t_ns{0};     // its header timestamp [ns]
  bool have_cmd{false};   // false until the first CommandMessage arrives
  bool map_live{false};   // obstacle snapshot exists and is fresh
};

// Flows down the pipeline; each shaping stage mutates it in place.
struct ShapedIntent {
  Twist2 u_body;          // shaped intent, BODY frame [m/s, rad/s]
  bool fresh{false};      // operator link live (deadman not tripped)
  double v_cap_mps{0.0};  // speed bound for this tick, consumed by the
                          // safety filter (FilterInput::v_cap_mps)
};

class IntentShaper {
 public:
  // `params` must outlive the pipeline (app/ owns both; Params is declared
  // first). Non-copyable: it borrows params_ and carries per-tick state.
  explicit IntentShaper(const Params& params) : params_(params) {}
  IntentShaper(const IntentShaper&) = delete;
  IntentShaper& operator=(const IntentShaper&) = delete;

  // One call per 200 Hz tick. Initializes the intent from ctx (zero twist
  // until the first command), computes dt from successive now_ns, then runs
  // every shaping stage in order (deadman -> degraded_cap -> speed_clamp ->
  // slew_limit). The stages are plain functions in the .cpp: the set is fixed
  // at compile time, so there is no stage interface to dispatch through.
  ShapedIntent shape(const StageContext& ctx);

 private:
  double nextDt(TimeNs now_ns);

  const Params& params_;
  Vec2 prev_xy_{};        // slew-limiter state: previous shaped planar intent
                          // [m/s, BODY]
  TimeNs prev_now_ns_{0}; // previous tick time, for dt [ns]
};

} // namespace omninav
