// WASD: translate; Q/E: yaw; Shift: boost; Esc: quit.
// Drag to orbit (left) or pan (right); scroll to zoom. 1–4: presets; R: reset; H: help.
#include <GLFW/glfw3.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <fstream>
#include <memory>
#include <string>
#include "app/drive_session.h"
#include "app/desktop_windows.h"
#include "app/contact_observer.h"
#include "app/trial_trace.h"
#include "app/gui_pacing.h"
#include "app/runtime_settings.h"
#include "app/viewer_scene.h"
#include "bridge/ros2_bridge.h"
#include "bridge/navigation_gateway.h"
#include "sim/resource_guard.h"
#include "sim/simulation_plant.h"
#include "viz/console_window.h"
#include "viz/telemetry.h"
#include "viz/telemetry_tee.h"

namespace {
struct KeyboardIntentSource : CommandSource {
  GLFWwindow* w;
  uint64_t seq = 0;
  explicit KeyboardIntentSource(GLFWwindow* win) : w(win) {}
  bool poll(int64_t t_ns, OperatorCmd* out) override {
    const bool sh = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;
    const double v = sh ? 1.0 : 0.5, wz = sh ? 1.5 : 0.8;
    double vx = 0, vy = 0, om = 0;
    if (glfwGetKey(w, GLFW_KEY_W) == GLFW_PRESS) vx += v;
    if (glfwGetKey(w, GLFW_KEY_S) == GLFW_PRESS) vx -= v;
    if (glfwGetKey(w, GLFW_KEY_A) == GLFW_PRESS) vy += v;
    if (glfwGetKey(w, GLFW_KEY_D) == GLFW_PRESS) vy -= v;
    if (glfwGetKey(w, GLFW_KEY_Q) == GLFW_PRESS) om += wz;
    if (glfwGetKey(w, GLFW_KEY_E) == GLFW_PRESS) om -= wz;
    *out = {vx, vy, om, t_ns, seq++};
    return true;
  }
};

// Signal flag: set ONLY in the handler; all I/O happens on the loop thread.
volatile std::sig_atomic_t g_shutdown_signal = 0;
void handle_signal(int) { g_shutdown_signal = 1; }

// Use local wall time only for the recording filename, never for physics.
std::string defaultRrdPath() {
  const std::time_t now = std::time(nullptr);
  std::tm tm_buf{};
  localtime_r(&now, &tm_buf);
  char stamp[32];
  std::strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", &tm_buf);
  return std::string("logs/telemetry-") + stamp + ".rrd";
}

} // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT,  handle_signal);
  std::signal(SIGTERM, handle_signal);
  // Avoidance is on by default. Rerun modes: record, stream, or both.
  std::string scene = std::string(OMNINAV_SOURCE_DIR) + "/robot/jungle_arena.xml";
  bool avoid = true;
  std::string config_path = std::string(OMNINAV_SOURCE_DIR) + "/config/params.yaml";
  bool explicit_config = false;  // true iff config_path came from --config, not the compiled default
  std::string evaluation_csv;   // opt-in, simulation evaluation only
  bool want_console = true;  // console ON by default in GUI teleop
  bool want_ros2 = false;
  bool navigation = false;
  double start_x=0, start_y=0;
  double startup_delay_s = 0;  // full navigation launch opts into 30 s; teleop unchanged
  bool want_rerun = false, rerun_live = false, rerun_record = false;
  std::string rerun_path;  // empty + rerun_record -> defaultRrdPath() at construction
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--avoid") avoid = true;
    else if (arg == "--no-avoid") avoid = false;
    else if (arg == "--evaluation-csv") {
      if (++i >= argc) { std::fprintf(stderr, "--evaluation-csv needs a path\n"); return 1; }
      evaluation_csv = argv[i];
    } else if (arg == "--config") {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "--config requires a path argument\n");
        return 1;
      }
      config_path = argv[++i];
      explicit_config = true;
    } else if (arg == "--rerun") {
      want_rerun = true;
      rerun_record = true;
    } else if (arg == "--rerun-live") {
      want_rerun = true;
      rerun_record = true;
      rerun_live = true;
    } else if (arg == "--rerun-view") {
      want_rerun = true;
      rerun_live = true;  // view implies the live stream; no file
    } else if (arg == "--rerun-out") {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "--rerun-out requires a path argument\n");
        return 1;
      }
      rerun_path = argv[++i];
      want_rerun = true;
      rerun_record = true;
    } else if (arg == "--ros2") {
      want_ros2 = true;
    } else if (arg == "--navigation") {
      navigation = want_ros2 = true;
    } else if (arg == "--startup-delay") {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "--startup-delay requires seconds\n");
        return 1;
      }
      try { startup_delay_s = omninav::parseStartupDelay(argv[++i]); }
      catch (...) {
        std::fprintf(stderr, "--startup-delay must be finite nonnegative seconds\n");
        return 1;
      }
    } else if (arg == "--start") {
      if (i+2>=argc) { std::fprintf(stderr,"--start needs x y\n"); return 1; }
      try { start_x=std::stod(argv[++i]); start_y=std::stod(argv[++i]); }
      catch (...) { std::fprintf(stderr,"invalid start coordinates\n"); return 1; }
      if (!std::isfinite(start_x+start_y)) return 1;
    } else if (arg == "--no-console") {
      want_console = false;
    } else scene = arg;
  }

  // Rerun needs the avoidance stack's depth, map and filter data.
  if (want_rerun && !avoid) {
    std::fprintf(stderr,
                 "error: --rerun records the avoidance stack; it cannot be "
                 "combined with --no-avoid\n");
    return 1;
  }
  if (navigation && !avoid) { std::fprintf(stderr,"--navigation requires avoidance\n"); return 1; }

  // Check before opening a window. Only the compiled default config may be missing.
  const bool config_exists = std::ifstream(config_path).good();
  if (!config_exists && explicit_config) {
    std::fprintf(stderr,
                 "error: --config '%s' not found or unreadable\n",
                 config_path.c_str());
    return 1;
  }

  // Report missing ROS support even on a headless machine.
  std::unique_ptr<omninav::Ros2Bridge> ros_bridge;
  std::unique_ptr<omninav::NavigationGateway> nav_port;
  if (want_ros2) {
    try {
      const auto p = config_exists ? omninav::loadRuntimeSettings(config_path) : omninav::Params{};
      ros_bridge = omninav::makeRos2Bridge(p);
      if (navigation) nav_port = omninav::makeNavigationGateway(p);
      std::printf("[ros2] read-only visualization enabled; TF and trajectory are GROUND TRUTH\n");
    } catch (const std::exception& e) {
      std::fprintf(stderr, "error: %s\n", e.what());
      return 1;
    }
  }
  try {
    omninav::DesktopWindows windows;
    GLFWwindow* win = windows.viewer();

    SimulationPlant sim(scene);
    if (navigation) {
      sim.data()->qpos[0]=start_x; sim.data()->qpos[1]=start_y;
      mj_forward(sim.model(),sim.data());
    }
    KeyboardIntentSource src(win);
    if (!navigation) sim.setCommandSource(&src);

    // Missing default: warn and use compiled values. Invalid files always fail.
    omninav::Params params;
    if (config_exists) {
      params = omninav::loadRuntimeSettings(config_path);
    } else {
      std::fprintf(stderr,
                   "warning: config '%s' not found; using compiled-in defaults\n",
                   config_path.c_str());
    }

    // Declare sinks first so they outlive their borrowers.
    std::unique_ptr<omninav::Telemetry> telem;
    if (want_rerun) {
      omninav::TelemetryConfig tc;
      // Empty path = live view only (no file sink) -- the --rerun-view mode.
      tc.path = rerun_record
                    ? (rerun_path.empty() ? defaultRrdPath() : rerun_path)
                    : std::string();
      tc.live = rerun_live;
      if (rerun_live) {
        tc.viewer_path =
            std::string(OMNINAV_SOURCE_DIR) + "/.venv/bin/rerun";
        if (!std::ifstream(tc.viewer_path).good()) {
          std::fprintf(stderr,
                       "error: --rerun-live needs the pinned viewer at %s\n"
                       "  install it:  .venv/bin/pip install rerun-sdk==0.33.0\n",
                       tc.viewer_path.c_str());
          return 1;
        }
      }
      telem = omninav::makeTelemetry(tc, params);
      if (!telem) {
        std::fprintf(stderr,
                     "error: --rerun requested but recording is disabled; "
                     "reconfigure with -DOmNAV_RERUN=ON and rebuild\n");
        return 1;
      }
      if (rerun_record) {
        std::printf("[telemetry] %s -> %s%s\n",
                    rerun_live ? "live+file" : "file", tc.path.c_str(),
                    rerun_live ? "  (viewer window spawned, or an open one reused)"
                               : "");
      } else {
        std::printf("[telemetry] live view only (no file; record with "
                    "--rerun-live) -- viewer spawned, or an open one reused\n");
      }
    }

    // Both driving modes use the same console. Raw teleop has no safety telemetry.
    omninav::Console* console = nullptr;
    if (want_console && avoid) {
      omninav::ConsoleConfig cc;
      cc.scene = scene;
      cc.navigation = navigation;
      console = windows.openConsole(cc, params);
      if (!console) {
        std::printf("[console] compiled out (SWNAV_CONSOLE=OFF); "
                    "continuing without it\n");
      }
    }
    std::vector<omninav::Telemetry*> sinks;
    if (telem) sinks.push_back(telem.get());
    if (console) sinks.push_back(console->sink());
    std::unique_ptr<omninav::TelemetryTee> tee;
    omninav::Telemetry* active = nullptr;
    if (sinks.size() > 1) {
      tee = std::make_unique<omninav::TelemetryTee>(sinks);
      active = tee.get();
    } else if (sinks.size() == 1) {
      active = sinks.front();
    }

    // Share the viewer's current GL context for depth rendering.
    std::unique_ptr<omninav::DriveSession> drive;
    if (avoid || ros_bridge) sim.enableDepth(SimulationPlant::DepthGl::kExternalContext);
    if (avoid) {
      drive = std::make_unique<omninav::DriveSession>(params, nav_port.get(),
          [&](const Twist& executed) { sim.publishCommand(executed); }, active);
    }

    // Local copies for the guard report; updated via callbacks each step.
    RobotState  last_state{};
    omninav::ContactObserver contacts(sim.model());
    std::unique_ptr<omninav::TrialTrace> trace;
    if (!evaluation_csv.empty()) {
      if (!navigation) throw std::invalid_argument("evaluation CSV requires --navigation");
      trace = std::make_unique<omninav::TrialTrace>(evaluation_csv, params, sim.model(), sim.data());
    }
    OperatorCmd last_cmd{};
    const auto visualizationTruth = [&] {
      omninav::VisualizationTruth truth;
      truth.planar = last_state;
      truth.z_m = sim.data()->qpos[2];
      for (int i = 0; i < 4; ++i) truth.orientation_wxyz[i] = sim.data()->qpos[3 + i];
      truth.joints = sim.moduleFeedback();
      truth.obstacle_contact_samples=contacts.samples();
      return truth;
    };
    sim.onState([&](const RobotState& s) {
      last_state = s;
      contacts.sample(sim.model(), sim.data());  // evaluation only
      if (trace) trace->sample(sim.data(), contacts.samples());
      if (nav_port) {
        drive->onNavigationFeedback(sim.moduleFeedback(), s.t_ns);
      } else if (drive) drive->onManualState(s);
      if (ros_bridge) ros_bridge->onState(visualizationTruth());
    });
    sim.onCommand([&](const OperatorCmd& c) {
      if (nav_port) return; // no teleop/autonomous command race
      last_cmd = c;
      if (drive) drive->onManualCommand(c);
      else sim.publishCommand({c.vx_mps, c.vy_mps, c.wz_radps});
    });
    sim.onDepth([&](const DepthFrame& f) {
      if (drive) drive->onDepth(f);
      if (ros_bridge) ros_bridge->onDepth(f, visualizationTruth());
    });

    // Trip above the launcher's pruning budget to catch runaway recordings.
    GuardLimits gl;
    gl.max_logdir_gb = 6.0;
    if (const char* e = std::getenv("SWNAV_MAX_LOGDIR_GB")) gl.max_logdir_gb = std::atof(e);
    ResourceGuard guard(gl, "logs", nullptr);

    omninav::ViewerScene viewer(win, sim.model(), sim.data());

    // Show the initial robot before any physics/control tick. NAV's local
    // frame starts at zero encoder odom, not at the physical world start.
    if (active && startup_delay_s > 0) {
      active->setTickTime(0);
      active->logState(navigation ? omninav::Pose2{} : omninav::Pose2{
          sim.data()->qpos[0], sim.data()->qpos[1], 0}, omninav::Twist2{});
      omninav::Telemetry::Flow initial;
      initial.navigation = navigation;
      initial.t_ns = 0;
      active->logFlow(initial);
      active->logStatus(omninav::Telemetry::Status{});
    }

    // Vary ticks per frame, not the fixed physics timestep.
    double report_wall_s = 0.0, report_sim_s = 0.0;  // [pace] printout accumulators
    omninav::GuiPacing pacing(startup_delay_s, std::chrono::steady_clock::now());
    if (startup_delay_s > 0) {
      std::printf("[startup] physics and simulation clock held for %.1f wall seconds; windows remain live\n",
                  startup_delay_s);
      std::fflush(stdout);
    }
    while (!glfwWindowShouldClose(win) &&
           glfwGetKey(win, GLFW_KEY_ESCAPE) != GLFW_PRESS &&
           !g_shutdown_signal &&
           !(console && console->shouldClose())) {
      const auto frame = pacing.next(std::chrono::steady_clock::now());
      const int64_t n = frame.ticks;
      if (frame.started) {
        std::printf("[startup] hold complete; starting at simulation time %.3f s\n", sim.data()->time);
        std::fflush(stdout);
      }
      sim.step(n);                                        // n * 5 ms of physics
      if (!guard.check(sim.tick(), sim.data()->time, last_state, last_cmd,
                       frame.startup_remaining_s > 0)) break;

      report_wall_s += frame.wall_dt_s;
      report_sim_s  += static_cast<double>(n) * 0.005;
      if (report_wall_s >= 1.0) {
        // Observable real-time-tracking hook (can't be verified by a headless
        // build check, so it prints forever): sim/wall should sit near 1.00
        // whenever vsync is honored, at any refresh rate.
        std::printf("[pace] sim/wall = %.2f\n", report_sim_s / report_wall_s);
        report_wall_s = 0.0;
        report_sim_s  = 0.0;
      }

      viewer.render(avoid, frame.startup_remaining_s);
      // Draw measured steering after the last tick, not the requested wheel angles.
      if (active) active->logSteerAngles(sim.steerAngles());
      if (console) {
        console->setStartupRemaining(frame.startup_remaining_s);
        console->render();  // main thread, after the sim swap
      }
      glfwPollEvents();
    }
    drive.reset();      // Join perception while its telemetry sinks still exist.
    ros_bridge.reset(); // Drain visualization before leaving the simulator.
    sim.releaseGlResources();

    // Signal path: write report (I/O on loop thread, not inside the handler).
    if (g_shutdown_signal) {
      const std::string path = guard.writeReport("signal");
      if (!path.empty()) {
        std::fprintf(stderr, "Signal received; watchdog report: %s\n", path.c_str());
      }
      return 0;
    }

    // Guard trip: distinct exit code so callers can distinguish.
    if (guard.tripped()) {
      std::fprintf(stderr, "ResourceGuard tripped: %s\n  report: %s\n",
                   guard.reason().c_str(), guard.reportPath().c_str());
      return 2;
    }

    return 0;
  } catch (const std::exception& e) {
    // The plant and its worker unwound before DesktopWindows destroyed GLFW.
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
