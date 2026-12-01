#pragma once

#include "app/safety_runtime.h"
#include "bridge/navigation_gateway.h"

namespace omninav {

// Single callback thread. Select the command authority once at startup. The
// caller owns the gateway, plant output and optional sink; all outlive this session.
class DriveSession {
 public:
  using Publish = std::function<void(const Twist&)>;
  DriveSession(const Params& params, NavigationGateway* navigation, Publish publish,
               Telemetry* sink, SafetyRuntime::PerceptionMode mode = SafetyRuntime::PerceptionMode::kAsyncWorker);
  void onManualCommand(const OperatorCmd& cmd);
  void onManualState(const RobotState& state);
  void onNavigationFeedback(const ModuleFeedback& feedback, TimeNs now);
  void onDepth(const DepthFrame& frame);

 private:
  void execute(const Twist& filtered);
  NavigationGateway* const navigation_;
  Publish publish_;
  Telemetry* const sink_;
  TimeNs tick_{-1};
  SafetyRuntime safety_;  // joins the worker before other members are destroyed
};

}  // namespace omninav