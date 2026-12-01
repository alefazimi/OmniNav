#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <mujoco/mujoco.h>
#include "sim/io.h"
#include "sim/drivetrain/omni_kinematics.h"

class EglContext;  // forward-declared; gl_context.h is included only in simulation_plant.cpp

class SimulationPlant {
 public:
  // Module "firmware" constants (applied per tick in step(), not in the controller):
  // Vendor URDF steer velocity limit — bounds servo reaction torque (yaw kick) by
  // slewing steer targets instead of stepping them.
  static constexpr double kSteerRateMaxRadps = 6.5;
  // |contact offset|/r_wheel = 0.045/0.09 — rolling feedforward for the contact-arc
  // sweep while the module steers (per-side sign folded at the ctrl write).
  static constexpr double kCouple = 0.5;

  explicit SimulationPlant(const std::string& scene_xml_path);
  ~SimulationPlant();
  SimulationPlant(const SimulationPlant&) = delete;
  SimulationPlant& operator=(const SimulationPlant&) = delete;
  void onState(std::function<void(const RobotState&)> cb) { state_cb_ = std::move(cb); }
  void onModuleFeedback(std::function<void(const omninav::ModuleFeedback&)> cb) {
    feedback_cb_ = std::move(cb);
  }
  omninav::ModuleFeedback moduleFeedback() const;
  void onDepth(std::function<void(const DepthFrame&)> cb) { depth_cb_ = std::move(cb); }
  void onCommand(std::function<void(const OperatorCmd&)> cb) { cmd_cb_ = std::move(cb); }
  void setCommandSource(CommandSource* src) { cmd_src_ = src; }
  // Latches module targets from the twist; ctrl is written by step() each tick
  // (steer targets slewed at kSteerRateMaxRadps, coupling added at tick rate).
  // Must be called on the sim thread (e.g. from a callback) — the loop is single-threaded by design; no cross-thread calls.
  void publishCommand(const Twist& requested_body_twist);
  // Headless: own an EGL pbuffer. GUI: render in the caller's current GL context.
  // Do not create the private EGL context on a thread that owns a GLFW window.
  enum class DepthGl { kOwnEgl, kExternalContext };
  void enableDepth(DepthGl mode = DepthGl::kOwnEgl);
  // Idempotent. Release depth resources while the external GL context is still current,
  // before destroying its window. The destructor also calls this for owned contexts.
  void releaseGlResources();
  void step(int64_t n_ticks);
  const mjModel* model() const { return m_; }
  const mjData* data() const { return d_; }
  mjData* data() { return d_; }  // non-const: used in tests to seed initial qpos
  int64_t tick() const { return tick_; }
  // Measured steer angles [rad], FL/FR/BL/BR. Read after step() for the latest pose.
  std::array<double, 4> steerAngles() const {
    std::array<double, 4> out{};
    for (int i = 0; i < 4; ++i) out[i] = d_->qpos[steer_qposadr_[i]];
    return out;
  }

 private:
  void emitState();
  void applyModuleCtrl();                   // per-tick slew + coupling -> d_->ctrl
  void renderDepth(int cam);
  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;
  int base_body_ = -1;
  int steer_qposadr_[4] = {0,0,0,0};        // into qpos for current steer angle readback
  int steer_dofadr_[4] = {0,0,0,0};
  int wheel_qposadr_[4] = {0,0,0,0};
  int wheel_dofadr_[4] = {0,0,0,0};
  int actuator_id_[8] = {0,0,0,0,0,0,0,0};  // steer_fl..br, drive_fl..br
  omninav::OmniKinematics kinematics_;
  double steer_target_[4]  = {0,0,0,0};     // latest controller steer targets [rad]
  double wheel_base_[4]    = {0,0,0,0};     // latest signed wheel commands [rad/s], drive_sign folded
  double steer_applied_[4] = {0,0,0,0};     // slewed steer ctrl state [rad], init from qpos in ctor
  CommandSource* cmd_src_ = nullptr;
  std::function<void(const RobotState&)> state_cb_;
  std::function<void(const omninav::ModuleFeedback&)> feedback_cb_;
  std::function<void(const DepthFrame&)> depth_cb_;
  std::function<void(const OperatorCmd&)> cmd_cb_;
  int64_t tick_ = 0;
  bool depth_enabled_ = false;
  // Independent of depth_enabled_: set the instant mjv_makeScene succeeds, so
  // the destructor can free scn_'s heap buffers even if enableDepth() throws
  // partway through (e.g. a missing camera name) before depth_enabled_ is set.
  bool scene_allocated_ = false;
  // EGL offscreen depth — members live only after enableDepth().
  std::unique_ptr<EglContext> egl_ctx_;
  mjvScene   scn_{};
  mjvOption  vis_opt_{};
  mjrContext con_{};
  int cam_id_[4] = {-1, -1, -1, -1};  // name->id map filled by enableDepth()
  std::vector<float> raw_depth_;       // 424*240 raw [0,1] z-buffer
  std::vector<float> depth_m_;         // 424*240 linearized, metres, row-0=top
};
