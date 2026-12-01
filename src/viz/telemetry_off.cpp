// SDK-free factory for recording-disabled builds.

#include "viz/telemetry.h"

namespace omninav {

std::unique_ptr<Telemetry> makeTelemetry(const TelemetryConfig& cfg,
                                         const Params& params) {
  (void)cfg;
  (void)params;
  return nullptr;
}

} // namespace omninav
