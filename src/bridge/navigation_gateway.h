#pragma once
#include "core/messages.h"
#include "core/params.h"
#include "core/tracking_data.h"
#include <memory>

namespace omninav {
// Separate, opt-in bidirectional adapter. The visualization tap stays read-only.
class NavigationGateway {
 public:
  virtual ~NavigationGateway() = default;
  virtual RobotState onFeedback(const ModuleFeedback& feedback) = 0;
  virtual void onDepth(const DepthFrame& frame) = 0;
  virtual OperatorCmd command(TimeNs now) = 0;
  virtual bool enabled(TimeNs now) = 0;
  virtual TrackingDiagnostics diagnostics(TimeNs now) = 0;
};
std::unique_ptr<NavigationGateway> makeNavigationGateway(const Params& params);
} // namespace omninav