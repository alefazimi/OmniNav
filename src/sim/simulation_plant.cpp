#include "sim/simulation_plant.h"
#include "sim/depth.h"
#include "sim/drive_profile.h"
#include "sim/gl_context.h"
#include "sim/scheduler.h"
#include "sim/servo_util.h"
#include <array>
#include <cmath>
#include <stdexcept>

namespace {
const char* kSteerJoints[4] = {
  "mpo_700_caster_front_left_joint", "mpo_700_caster_front_right_joint",
  "mpo_700_caster_back_left_joint",  "mpo_700_caster_back_right_joint"};
const char* kWheelJoints[4] = {
  "mpo_700_wheel_front_left_joint", "mpo_700_wheel_front_right_joint",
  "mpo_700_wheel_back_left_joint", "mpo_700_wheel_back_right_joint"};
const char* kActuators[8] = {"steer_fl","steer_fr","steer_bl","steer_br",
                             "drive_fl","drive_fr","drive_bl","drive_br"};
// After drive polarity, the coupling sign is identical: axle and contact offset mirror together.
constexpr double kCoupleSign[4] = {+1.0, +1.0, +1.0, +1.0};
// Cap lateral wheel-surface speed [m/s] while steering toward the target.
constexpr double kLatBudgetMps = 0.02;
} // namespace

SimulationPlant::SimulationPlant(const std::string& path) {
  char err[1024] = {0};
  m_ = mj_loadXML(path.c_str(), nullptr, err, sizeof(err));
  if (!m_) throw std::runtime_error(std::string("SimulationPlant: model load failed: ") + err);
  d_ = mj_makeData(m_);
  if (!d_) {
    mj_deleteModel(m_);  // ctor throw skips the dtor; free here to avoid the leak
    m_ = nullptr;
    throw std::runtime_error("SimulationPlant: mj_makeData failed");
  }
  base_body_ = mj_name2id(m_, mjOBJ_BODY, "base_link");
  if (base_body_ < 0) throw std::runtime_error("SimulationPlant: body 'base_link' missing");
  for (int i = 0; i < 4; ++i) {
    const int j = mj_name2id(m_, mjOBJ_JOINT, kSteerJoints[i]);
    if (j < 0) throw std::runtime_error(std::string("SimulationPlant: steer joint missing: ") + kSteerJoints[i]);
    steer_qposadr_[i] = m_->jnt_qposadr[j];
    steer_dofadr_[i] = m_->jnt_dofadr[j];
    const int w = mj_name2id(m_, mjOBJ_JOINT, kWheelJoints[i]);
    if (w < 0) throw std::runtime_error(std::string("SimulationPlant: wheel joint missing: ") + kWheelJoints[i]);
    wheel_qposadr_[i] = m_->jnt_qposadr[w];
    wheel_dofadr_[i] = m_->jnt_dofadr[w];
    // Start slew at the model's initial joint angle, before the first physics tick.
    steer_applied_[i] = d_->qpos[steer_qposadr_[i]];
    steer_target_[i]  = steer_applied_[i];
  }
  for (int i = 0; i < 8; ++i) {
    actuator_id_[i] = mj_name2id(m_, mjOBJ_ACTUATOR, kActuators[i]);
    if (actuator_id_[i] < 0) throw std::runtime_error(std::string("SimulationPlant: actuator missing: ") + kActuators[i]);
  }
}

SimulationPlant::~SimulationPlant() {
  // Also covers headless callers; explicit GL release is idempotent.
  releaseGlResources();
  if (d_) mj_deleteData(d_);
  if (m_) mj_deleteModel(m_);
}

void SimulationPlant::releaseGlResources() {
  // Scene allocation can succeed before depth setup throws.
  if (scene_allocated_) {
    mjv_freeScene(&scn_);
    scene_allocated_ = false;
  }
  if (depth_enabled_) {
    // Free the renderer before releasing its GL context; external contexts are borrowed.
    mjr_freeContext(&con_);
    egl_ctx_.reset();
    depth_enabled_ = false;
  }
}

void SimulationPlant::publishCommand(const Twist& requested_body_twist) {
  const auto targets = kinematics_.solve_module_targets(requested_body_twist, steerAngles());
  for (int i = 0; i < 4; ++i) {
    steer_target_[i] = targets[i].steer_rad;
    // FL(0) and BL(2) wheel bodies have identity quat → effective drive axis (0,-1,0)
    // in the caster (parent) frame. FR(1) and BR(3) wheel bodies have ~180° body quat
    // around z → effective axis (0,+1,0) in the caster frame.
    // Negate left-side (even index) so all wheels roll in the commanded direction.
    const double drive_sign = (i & 1) ? 1.0 : -1.0;   // odd=right=+1, even=left=-1
    wheel_base_[i] = drive_sign * targets[i].wheel_radps;
  }
}

// Slew steering each physics tick, limit lateral scrub, then add steer-drive coupling.
void SimulationPlant::applyModuleCtrl() {
  const double dt = m_->opt.timestep;                 // [s]
  const double max_step = kSteerRateMaxRadps * dt;    // [rad/tick]
  for (int i = 0; i < 4; ++i) {
    const double next = slewToward(steer_applied_[i], steer_target_[i], max_step);
    const double slew_rate = (next - steer_applied_[i]) / dt;   // [rad/s], in [-6.5, 6.5]
    steer_applied_[i] = next;
    d_->ctrl[actuator_id_[i]] = steer_applied_[i];
    // driveProfileRadps wraps the signed error before computing lateral scrub.
    const double theta_err = steer_target_[i] - steer_applied_[i];   // [rad]
    const double wheel_ctrl = driveProfileRadps(wheel_base_[i], theta_err,
                                                 omninav::OmniKinematics::kWheelRadiusM, kLatBudgetMps);
    d_->ctrl[actuator_id_[4 + i]] = wheel_ctrl + kCoupleSign[i] * kCouple * slew_rate;
  }
}

omninav::ModuleFeedback SimulationPlant::moduleFeedback() const {
  omninav::ModuleFeedback f;
  f.t_ns = static_cast<int64_t>(std::llround(d_->time * 1e9));
  for (int i = 0; i < 4; ++i) {
    f.steer_rad[i] = d_->qpos[steer_qposadr_[i]];
    f.steer_rate_radps[i] = d_->qvel[steer_dofadr_[i]];
    f.wheel_rad[i] = d_->qpos[wheel_qposadr_[i]];
    f.wheel_rate_radps[i] = d_->qvel[wheel_dofadr_[i]];
  }
  return f;
}

void SimulationPlant::emitState() {
  if (feedback_cb_) feedback_cb_(moduleFeedback());
  if (!state_cb_) return;
  RobotState s{};
  s.x_m = d_->qpos[0]; s.y_m = d_->qpos[1];
  const double qw = d_->qpos[3], qx = d_->qpos[4], qy = d_->qpos[5], qz = d_->qpos[6];
  s.yaw_rad = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
  mjtNum v6[6];
  mj_objectVelocity(m_, d_, mjOBJ_BODY, base_body_, v6, /*flg_local=*/0);
  s.vx_mps = v6[3]; s.vy_mps = v6[4]; s.yaw_rate_radps = v6[2];
  s.t_ns = static_cast<int64_t>(std::llround(d_->time * 1e9));
  state_cb_(s);
}

void SimulationPlant::step(int64_t n_ticks) {
  for (int64_t k = 0; k < n_ticks; ++k) {
    const TickPlan plan = planTick(tick_);
    if (plan.poll_teleop && cmd_src_ && cmd_cb_) {
      OperatorCmd c;
      if (cmd_src_->poll(static_cast<int64_t>(std::llround(d_->time * 1e9)), &c)) cmd_cb_(c);
    }
    applyModuleCtrl();   // firmware: slew + coupling, every tick, before physics
    mj_step(m_, d_);
    emitState();
    if (depth_enabled_ && plan.render_cam >= 0) renderDepth(plan.render_cam);
    ++tick_;
  }
}

void SimulationPlant::enableDepth(DepthGl mode) {
  // kOwnEgl: this EGL context is incompatible with the GLFW context used by
  // src/app/simulator_main.cpp -- do not use this mode when a GLFW window is active.
  // kExternalContext: skip owning a context; the caller's is already current
  // (see the DepthGl doc in simulation_plant.h) and must outlive this SimulationPlant.
  if (mode == DepthGl::kOwnEgl) egl_ctx_ = std::make_unique<EglContext>();
  mjv_defaultOption(&vis_opt_);
  mjv_makeScene(m_, &scn_, 2000);
  scene_allocated_ = true;  // independent of depth_enabled_ -- see ~SimulationPlant
  mjr_defaultContext(&con_);
  // EGL core-profile extension probing can emit GL_INVALID_OPERATION here.
  mjr_makeContext(m_, &con_, mjFONTSCALE_150);
  raw_depth_.resize(424 * 240);
  depth_m_.resize(424 * 240);
  static const char* kCamNames[4] = {"cam_front", "cam_left", "cam_back", "cam_right"};
  for (int k = 0; k < 4; ++k) {
    cam_id_[k] = mj_name2id(m_, mjOBJ_CAMERA, kCamNames[k]);
    if (cam_id_[k] < 0)
      throw std::runtime_error(std::string("enableDepth: camera missing: ") + kCamNames[k]);
  }
  depth_enabled_ = true;
}

void SimulationPlant::renderDepth(int cam) {
  if (!depth_cb_) return;
  // The GUI shares this GL context and may have rebound the window framebuffer.
  mjr_setBuffer(mjFB_OFFSCREEN, &con_);
  mjvCamera c; mjv_defaultCamera(&c);
  c.type = mjCAMERA_FIXED;
  c.fixedcamid = cam_id_[cam];
  mjrRect vp{0, 0, 424, 240};
  mjv_updateScene(m_, d_, &vis_opt_, nullptr, &c, mjCAT_ALL, &scn_);
  mjr_render(vp, &scn_, &con_);
  mjr_readPixels(nullptr, raw_depth_.data(), vp, &con_);
  const double near = m_->vis.map.znear * m_->stat.extent;
  const double far  = m_->vis.map.zfar  * m_->stat.extent;
  for (size_t i = 0; i < raw_depth_.size(); ++i)
    depth_m_[i] = linearizeDepth(raw_depth_[i], near, far);
  // mjr_readPixels returns rows bottom-up; flip so row 0 = image top.
  for (int r = 0; r < 120; ++r)
    for (int col = 0; col < 424; ++col)
      std::swap(depth_m_[r * 424 + col], depth_m_[(239 - r) * 424 + col]);
  DepthFrame f{cam, depth_m_.data(), 424, 240,
               static_cast<int64_t>(std::llround(d_->time * 1e9))};
  depth_cb_(f);
}
