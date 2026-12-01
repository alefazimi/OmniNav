// Compare the composed command path to the original inline control + final gate
// on identical input. A virtual gateway supplies ONLY wheel-derived state here.
#include "app/drive_session.h"
#include "bridge/command_freshness.h"
#include <iostream>
#include <vector>

using namespace omninav;

namespace {
struct FakeGateway final : NavigationGateway {
  bool permit = true;
  int frames = 0;
  RobotState onFeedback(const ModuleFeedback& f) override { return {0,0,0,0,0,0,f.t_ns}; }
  void onDepth(const DepthFrame&) override { ++frames; }
  OperatorCmd command(TimeNs t) override { return {.3,0,0,t,1}; }
  bool enabled(TimeNs) override { return permit; }
  TrackingDiagnostics diagnostics(TimeNs) override { return {}; }
};

bool replay(bool navigation) {
  Params p;
  FakeGateway nav;
  const auto mode = SafetyRuntime::PerceptionMode::kInlineSync;
  std::vector<Twist> actual, expected;
  DriveSession session(p, navigation ? &nav : nullptr,
                       [&](Twist t){ actual.push_back(t); }, nullptr, mode);
  SafetyRuntime reference(p, [&](Twist t){
    expected.push_back(navigation && (!nav.permit || reference.lastTickDegraded()) ? Twist{} : t);
  }, mode);
  const int w = p.img_width_px, h = p.img_height_px;
  std::vector<float> pixels(w*h, 3.0f);
  bool motion = false, stale_after_motion = false;
  for (int i=0; i<240; ++i) {
    const TimeNs t = (i+1)*5000000LL;
    RobotState state{0,0,0,0,0,0,t};
    OperatorCmd keyboard{-.2,0,0,t,1};
    ModuleFeedback feedback{}; feedback.t_ns = t;
    nav.permit = i < 20 || i >= 40;
    // Both calls deliberately made: the mode must ignore the other authority.
    session.onManualCommand(keyboard);
    session.onManualState(state);
    session.onNavigationFeedback(feedback, t);
    reference.onCommand(navigation ? nav.command(t) : keyboard);
    reference.onState(state);
    if (actual.size() != expected.size() || expected.size() != static_cast<size_t>(i+1)) return false;
    const auto a = actual.back(), e = expected.back();
    if (a.vx_mps != e.vx_mps || a.vy_mps != e.vy_mps || a.wz_radps != e.wz_radps) return false;
    if (navigation && (reference.lastTickDegraded() || !nav.permit)) {
      if (a.vx_mps != 0 || a.vy_mps != 0 || a.wz_radps != 0) return false;
      stale_after_motion |= motion && reference.lastTickDegraded();
    }
    motion |= navigation ? a.vx_mps > 0 : a.vx_mps < 0;
    if (i < 50 && i%5 == 0) {
      DepthFrame f{i/5%4,pixels.data(),w,h,t};
      session.onDepth(f); reference.onDepth(f);
    }
  }
  return motion && (navigation ? stale_after_motion && nav.frames == 10 : nav.frames == 0);
}
} // namespace

int main() {
  using namespace std::chrono_literals;
  if (commandFresh(250000001,1,1s) && !commandFresh(250000002,1,1s) &&
      !commandFresh(1,1,1001ms) && !commandFresh(1,0,0ms) && !commandFresh(1,2,0ms) &&
      replay(false) && replay(true)) return 0;
  std::cerr << "drive equivalence, authority, or stop contract failed\n";
  return 1;
}