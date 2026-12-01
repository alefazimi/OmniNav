#include "app/drive_session.h"
#include <utility>

namespace omninav {

DriveSession::DriveSession(const Params& params, NavigationGateway* navigation, Publish publish,
                           Telemetry* sink, SafetyRuntime::PerceptionMode mode)
    : navigation_(navigation), publish_(std::move(publish)), sink_(sink),
      safety_(params, [this](const Twist& filtered) { execute(filtered); }, mode, sink) {}

void DriveSession::onManualCommand(const OperatorCmd& cmd) {
  if (!navigation_) safety_.onCommand(cmd);
}

void DriveSession::onManualState(const RobotState& state) {
  if (navigation_) return;
  tick_ = state.t_ns;
  safety_.onState(state);
}

void DriveSession::onNavigationFeedback(const ModuleFeedback& feedback, TimeNs now) {
  if (!navigation_) return;
  auto odom = navigation_->onFeedback(feedback);
  tick_ = odom.t_ns = now;
  safety_.onCommand(navigation_->command(now));
  safety_.onState(odom);
}

void DriveSession::onDepth(const DepthFrame& frame) {
  safety_.onDepth(frame);
  if (navigation_) navigation_->onDepth(frame);
}

void DriveSession::execute(const Twist& filtered) {
  const bool stopped = navigation_ && (!navigation_->enabled(tick_) || safety_.lastTickDegraded());
  const Twist executed = stopped ? Twist{} : filtered;
  publish_(executed);
  if (!sink_) return;
  Telemetry::Flow flow;
  flow.t_ns = tick_;
  flow.navigation = navigation_ != nullptr;
  flow.gate_stopped = stopped;
  flow.executed_body = {executed.vx_mps, executed.vy_mps, executed.wz_radps};
  if (navigation_) flow.tracking = navigation_->diagnostics(tick_);
  sink_->logFlow(flow);
}

}  // namespace omninav