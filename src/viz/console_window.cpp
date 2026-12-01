#include "viz/console_window.h"

#include "viz/console_geom.h"
#include "viz/console_sink.h"
#include "viz/console_state.h"
#include "viz/robot_silhouette.h"
#include "viz/console_layout.h"
#include "viz/console_widgets.h"
#include "viz/depth_view.h"
#include "viz/navigation_map.h"
#include "perception/fov_overlay.h"  // robotMarkerStrips only; no FOV drawing

#include <GLFW/glfw3.h>
#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <chrono>

namespace omninav {
namespace {

class ImGuiConsole final : public Console {
 public:
  ImGuiConsole(const ConsoleConfig& cfg, const Params& params)
      : cfg_(cfg),
        params_(params),
        sink_(state_, params) {
    // GLFW is already initialized by src/app/simulator_main.cpp (window A). Create window B
    // sharing NO context (its own GL objects), swap interval 0 so a second
    // vsync wait never halves the sim pace.
    win_ = glfwCreateWindow(1280, 960, cfg_.title.c_str(), nullptr, nullptr);
    if (!win_) throw std::runtime_error("console: glfwCreateWindow failed");
    glfwMakeContextCurrent(win_);
    glfwSwapInterval(0);
    IMGUI_CHECKVERSION();
    imgui_ctx_ = ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;  // fixed/computed layout -- no imgui.ini
    ImGui::StyleColorsDark();
    auto& style=ImGui::GetStyle();
    style.WindowRounding=0; style.ChildRounding=6; style.FrameRounding=4;
    style.Colors[ImGuiCol_WindowBg]=ImVec4(0.055f,0.07f,0.095f,1);
    style.Colors[ImGuiCol_ChildBg]=ImVec4(0.075f,0.095f,0.125f,1);
    style.Colors[ImGuiCol_Button]=ImVec4(0.10f,0.22f,0.28f,1);
    style.Colors[ImGuiCol_CheckMark]=ImVec4(0.25f,0.85f,0.95f,1);
    if (!ImGui_ImplGlfw_InitForOpenGL(win_, true) ||
        !ImGui_ImplOpenGL3_Init("#version 130")) {
      throw std::runtime_error("console: ImGui backend init failed");
    }
    glGenTextures(kNumCams, tex_.data());
    for (unsigned t : tex_) {
      glBindTexture(GL_TEXTURE_2D, t);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    // Whoever calls render() re-asserts context A; leave B current is fine
    // because simulator_main.cpp makes A current at the top of each loop iteration.
  }

  ~ImGuiConsole() override {
    // Teardown order (verified necessary): B's ImGui + textures first, while B is
    // current, BEFORE simulator_main.cpp tears down window A and calls glfwTerminate.
    // Save/restore the caller's context so simulator_main.cpp's own GL teardown (which
    // needs window A current) is unaffected by destroying window B.
    if (!win_) return;
    GLFWwindow* prev = glfwGetCurrentContext();
    if (prev == win_) prev = nullptr;  // about to destroy win_
    glfwMakeContextCurrent(win_);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext(imgui_ctx_);
    glDeleteTextures(kNumCams, tex_.data());
    glfwDestroyWindow(win_);
    glfwMakeContextCurrent(prev);  // restore window A (current when reset())
  }

  Telemetry* sink() override { return &sink_; }
  void setStartupRemaining(double seconds) override { startup_remaining_s_ = seconds; }
  bool shouldClose() const override {
    return glfwWindowShouldClose(win_) ||
           glfwGetKey(win_, GLFW_KEY_ESCAPE) == GLFW_PRESS;
  }

  void render() override {
    // While frozen, check the live clock without copying the map or driven path.
    const TimeNs tick = state_.tickStamp();
    const auto wall = std::chrono::steady_clock::now();
    if (tick != live_tick_ns_) {
      live_tick_ns_ = tick;
      last_control_wall_ = wall;
    }
    control_stalled_ = tick < 0 || wall - last_control_wall_ > std::chrono::milliseconds(500);
    if (!display_.frozen) display_.frame = state_.snapshot();
    last_tick_ns_ = display_.frame.t_ns;
    // Save/restore the caller's GL context (window A). simulator_main.cpp keeps window
    // A current across loop iterations -- the next sim.step() renders depth
    // into A's context (kExternalContext) -- so render() MUST NOT leave B (or
    // null) current on return. Self-contained: no simulator_main.cpp coupling.
    GLFWwindow* prev = glfwGetCurrentContext();
    glfwMakeContextCurrent(win_);
    if (!display_.frozen) uploadPanels();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    drawLayout();
    ImGui::Render();
    int wb = 0, hb = 0;
    glfwGetFramebufferSize(win_, &wb, &hb);
    glViewport(0, 0, wb, hb);
    glClearColor(0.06f, 0.07f, 0.09f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(win_);
    glfwMakeContextCurrent(prev);  // restore window A's context
  }

 private:
  void uploadPanels() {
    std::vector<std::uint8_t> buf;
    std::size_t w = 0, h = 0;
    TimeNs t = 0;
    for (int i = 0; i < kNumCams; ++i) {
      PanelSlot& slot = state_.panel(static_cast<CamId>(i));
      if (slot.read(buf, w, h, t) && w > 0 && h > 0) {  // uploads outside lock
        texture_stamp_[i] = t;
        glBindTexture(GL_TEXTURE_2D, tex_[i]);
        if (w != tw_[i] || h != th_[i]) {
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, (GLsizei)w, (GLsizei)h, 0,
                       GL_RGB, GL_UNSIGNED_BYTE, buf.data());
          tw_[i] = w;
          th_[i] = h;
        } else {
          glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, (GLsizei)w, (GLsizei)h,
                          GL_RGB, GL_UNSIGNED_BYTE, buf.data());
        }
      }
    }
    glBindTexture(GL_TEXTURE_2D, 0);
  }

  // Order matches CamId ordinals (kFront=0,kBack=1,kLeft=2,kRight=3); the 3x2
  // grid draws left/front/right across the top row; back sits bottom-middle.
  void panelImage(CamId cam, const LayoutRect& r) {
    const int i = static_cast<int>(cam);
    const TimeNs age = last_tick_ns_ - texture_stamp_[i];
    const bool stale = consoleStale(last_tick_ns_, texture_stamp_[i], cfg_.stale_after_ns) ||
                       (!display_.frozen && control_stalled_);
    const ImVec4 tint = stale ? ImVec4(0.35f, 0.35f, 0.35f, 1.0f)
                              : ImVec4(1, 1, 1, 1);
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    ImGui::Image((ImTextureID)(intptr_t)tex_[i], ImVec2(r.w, r.h),
                 ImVec2(0, 0), ImVec2(1, 1), tint);
    if (ImGui::IsItemClicked()) selected_cam_ = cam;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    char lbl[64];
    if (texture_stamp_[i] < 0) std::snprintf(lbl, sizeof(lbl), "%s  MISSING", camName(cam));
    else std::snprintf(lbl, sizeof(lbl), "%s  %.0f ms%s", camName(cam), age / 1e6,
                       stale ? " STALE" : "");
    dl->AddText(ImVec2(pos.x + 5, pos.y + 4),
                IM_COL32(255, 255, 160, 255), lbl);
  }

  void drawLayout() {
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::Begin("console", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                     ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    ImGui::Checkbox("Freeze display", &display_.frozen);
    ImGui::SameLine();
    ImGui::Text("%s | %.3f s | %.0f FPS", consoleModeName(display_.frame.status.mode), last_tick_ns_/1e9, ImGui::GetIO().Framerate);
    ImGui::SameLine(); ImGui::TextColored(ImVec4(0.25f,0.85f,0.95f,1),"OmniNav");
    if (startup_remaining_s_ > 0)
      ImGui::TextColored(ImVec4(1,0.8f,0.3f,1), "STARTUP HOLD: %.0f s | physics / simulation clock paused; view controls live",
                         std::ceil(startup_remaining_s_));
    else if (display_.frozen)
      ImGui::TextColored(ImVec4(1,0.65f,0.2f,1), "DISPLAY FROZEN - NOT A SIM PAUSE | live tick %.3f s%s", live_tick_ns_/1e9,
                         control_stalled_ ? " (control stalled)" : " (simulation running)");
    else if (control_stalled_)
      ImGui::TextColored(ImVec4(1,0.4f,0.3f,1), "CONTROL TELEMETRY MISSING / STALLED (>500 ms wall time)");
    else ImGui::TextUnformatted("LIVE | Drive in the simulator window; console controls never command motion.");
    ImGui::TextWrapped("Scene: %s", cfg_.scene.empty() ? "unspecified" : cfg_.scene.c_str());
    const auto viewport = ImGui::GetContentRegionAvail();
    const auto canvas = dashboardCanvas(viewport.x, viewport.y, ImGui::GetStyle().ScrollbarSize);
    ImGui::SetNextWindowContentSize(ImVec2(canvas.w, canvas.h));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0,0));
    ImGui::BeginChild("dashboard_scroll", ImVec2(0,0), ImGuiChildFlags_None,
                      ImGuiWindowFlags_HorizontalScrollbar);
    ImGui::PopStyleVar();
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const auto l = dashboardLayout(canvas.w, canvas.h);
    auto scr = [&](LayoutRect r) { r.x += origin.x; r.y += origin.y; return r; };
    auto child = [&](const char* name, LayoutRect r, auto content, ImGuiWindowFlags flags = 0) {
      r = scr(r);
      ImGui::SetCursorScreenPos(ImVec2(r.x,r.y));
      ImGui::BeginChild(name,ImVec2(r.w,r.h),ImGuiChildFlags_Border,flags);
      content();
      ImGui::EndChild();
    };
    drawMap(scr(l.map));
    child("cameras",l.detail,[&] {
      ImGui::TextUnformatted("OBSTACLE CAMERAS - click a preview to select");
      cameraLegend();
      const auto o = ImGui::GetCursorScreenPos();
      const auto a = ImGui::GetContentRegionAvail();
      const float cw = params_.img_width_px, ch = params_.img_height_px;
      const float top = a.y*0.62f;
      ImGui::PushID("selected");
      panelImage(selected_cam_,aspectFitRect({o.x,o.y,a.x,top},cw,ch));
      ImGui::PopID();
      for (int i=0;i<kNumCams;++i) {
        ImGui::PushID(i);
        panelImage(static_cast<CamId>(i),aspectFitRect(
            {o.x+(i%2)*a.x/2,o.y+top+(i/2)*(a.y-top)/2,a.x/2-4,(a.y-top)/2-4},cw,ch));
        ImGui::PopID();
      }
    }, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    child("flow",l.lower_left,[&] { consoleFlow(display_.frame); });
    child("motion",l.lower_right,[&] { consoleMotion(display_.frame); });
    child("health",l.status,[&] { consoleHealthStrip(display_.frame); },
          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    // Content size is explicit: no trailing Dummy beyond the canvas bottom.
    ImGui::EndChild();
    ImGui::End();
  }

  void cameraLegend() {
    ImGui::TextWrapped("Z-depth 0 .. %.1f m | black: invalid / masked / beyond range",params_.obstacle_view_far_m);
    const auto o=ImGui::GetCursorScreenPos();
    const float width=ImGui::GetContentRegionAvail().x;
    auto* dl=ImGui::GetWindowDrawList();
    auto color=[](double t) { const auto c=obstacleDistanceColor(t); return IM_COL32(c[0],c[1],c[2],255); };
    for(int i=0;i<3;++i)
      dl->AddRectFilledMultiColor(ImVec2(o.x+width*i/3,o.y),ImVec2(o.x+width*(i+1)/3,o.y+8),
          color(i/3.0),color((i+1)/3.0),color((i+1)/3.0),color(i/3.0));
    for(int i=0;i<4;++i) {
      char label[32]; std::snprintf(label,sizeof(label),"%.1f m",params_.obstacle_view_far_m*i/3);
      const float x=o.x+width*i/3-(i==3 ? ImGui::CalcTextSize(label).x : 0);
      dl->AddText(ImVec2(x,o.y+10),color(i/3.0),label);
    }
    ImGui::Dummy(ImVec2(width,28));
  }

  void drawMap(const LayoutRect& r) {
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    ImGui::BeginChild("occ", ImVec2(r.w, r.h), ImGuiChildFlags_Border,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    const bool nav=cfg_.navigation || display_.frame.flow.navigation;
    const auto markers=nav ? navigationLandmarks(display_.frame,!display_.frozen && control_stalled_) : MapLandmarks{};
    ImGui::Text("OPERATOR MAP | %s +Y up [m]",nav ? "encoder odom" : "simulator world");
    ImGui::Checkbox("Follow", &map_follow_); ImGui::SameLine();
    if (ImGui::Button("Reset map")) { map_follow_=true; map_px_per_m_=60; }
    ImGui::SameLine();
    ImGui::BeginDisabled(!markers.home.drawable || !markers.goal.drawable);
    const bool fit=ImGui::Button("Fit Home/Goal");
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Layers")) ImGui::OpenPopup("map_layers");
    if (ImGui::BeginPopup("map_layers")) {
      ImGui::Checkbox("Obstacle cells", &show_cells_);
      ImGui::Checkbox("Latest scan", &show_scan_);
      ImGui::Checkbox("Footprint", &show_robot_);
      ImGui::Checkbox("Complete driven path", &show_trail_);
      ImGui::Checkbox("Velocity arrows", &show_velocity_);
      ImGui::EndPopup();
    }
    const auto& m = display_.frame.map;
    ImGui::Text("Map t=%.3f s%s | scroll zoom, drag pan", m.t_ns/1e9,
                consoleStale(last_tick_ns_,m.t_ns,cfg_.stale_after_ns) ||
                (!display_.frozen && control_stalled_) ? " MISSING/STALE" : "");
    auto health=[](LandmarkHealth h) { return h==LandmarkHealth::kFresh ? "" : h==LandmarkHealth::kStale ? " STALE" : " MISSING"; };
    auto coordinate=[&](const char* name, const MapLandmark& marker, ImVec4 col) {
      if(marker.drawable) ImGui::TextColored(col,"%s (%.2f, %.2f)%s",name,marker.local.x,marker.local.y,health(marker.health));
      else ImGui::TextColored(col,"%s MISSING",name);
    };
    coordinate("Home",markers.home,ImVec4(0.25f,0.85f,0.95f,1)); ImGui::SameLine();
    coordinate("Goal",markers.goal,ImVec4(1,0.78f,0.27f,1));
    const auto& tracking=display_.frame.flow.tracking;
    if(!nav) ImGui::TextDisabled("Teleop: no navigation session / final goal");
    else if(tracking.goal_valid)
      ImGui::TextWrapped("Final goal map (%.2f, %.2f) | map->odom TF%s",tracking.goal_map.x,tracking.goal_map.y,
                  !markers.goal.drawable ? " MISSING" : markers.goal.health==LandmarkHealth::kStale ? " / data STALE" : " fresh");
    else ImGui::TextDisabled("Waiting for final navigation goal / map->odom TF");
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const auto available=ImGui::GetContentRegionAvail();
    const ImVec2 sz(std::max(1.0f,available.x),std::max(1.0f,available.y));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(o, ImVec2(o.x + sz.x, o.y + sz.y),
                      IM_COL32(16, 18, 24, 255));
    // Scroll-wheel zoom (robot-centered; no pan). An invisible hit item over
    // the map gates on hover; the GLFW backend already feeds io.MouseWheel
    // (install_callbacks=true, design spec 5.1). R while hovering resets to 60.
    ImGui::SetCursorScreenPos(o);
    ImGui::InvisibleButton("map_hit", sz);
    if (ImGui::IsItemHovered()) {
      const float wheel = ImGui::GetIO().MouseWheel;
      if (wheel != 0.0f) map_px_per_m_ = clampZoom(map_px_per_m_, wheel);
      if (ImGui::IsKeyPressed(ImGuiKey_R, false)) { map_px_per_m_ = 60.0f; map_follow_=true; }
    }
    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
      map_follow_ = false;
      map_center_.x -= ImGui::GetIO().MouseDelta.x/map_px_per_m_;
      map_center_.y += ImGui::GetIO().MouseDelta.y/map_px_per_m_;
    }
    const Pose2 pose = display_.frame.pose;
    if(fit) {
      const auto fitted=fitNavigationView(markers.home.local,markers.goal.local,{pose.x_m,pose.y_m},sz.x,sz.y);
      map_follow_=false; map_center_=fitted.center_w; map_px_per_m_=fitted.px_per_m;
    }
    if (map_follow_) map_center_ = {pose.x_m,pose.y_m};
    PanelView v;
    v.cx_px = o.x + sz.x * 0.5f;
    v.cy_px = o.y + sz.y * 0.5f;
    v.px_per_m = map_px_per_m_;
    v.center_w = map_center_;
    // Frame-anchored metric grid; coarsen when fitting a distant goal to bound
    // draw work. Clip overlays below controls.
    dl->PushClipRect(o,ImVec2(o.x+sz.x,o.y+sz.y),true);
    const auto low=panelToWorld(v,{o.x,o.y+sz.y});
    const auto high=panelToWorld(v,{o.x+sz.x,o.y});
    const double grid_m=std::pow(10.0,std::max(0.0,std::ceil(std::log10(35.0/v.px_per_m))));
    for (double x=std::ceil(low.x/grid_m)*grid_m;x<=high.x;x+=grid_m) {
      const auto px=worldToPanel(v,{x,0});
      dl->AddLine(ImVec2(px.x,o.y),ImVec2(px.x,o.y+sz.y),IM_COL32(40,44,56,255));
    }
    for (double y=std::ceil(low.y/grid_m)*grid_m;y<=high.y;y+=grid_m) {
      const auto px=worldToPanel(v,{0,y});
      dl->AddLine(ImVec2(o.x,px.y),ImVec2(o.x+sz.x,px.y),IM_COL32(40,44,56,255));
    }
    // Occupied cells (discs), driven path, robot and session landmarks.
    const float cr = static_cast<float>(params_.cell_m * 0.5) * v.px_per_m;
    if (show_cells_) for (const Vec2& p : m.snapshot_pts_w) {
      const Vec2 px = worldToPanel(v, p);
      dl->AddCircleFilled(ImVec2(px.x, px.y), cr < 1.0f ? 1.0f : cr,
                          IM_COL32(230, 90, 60, 255));
    }
    auto drawStrips = [&](const std::vector<std::vector<Vec2>>& strips,
                          ImU32 col) {
      for (const auto& s : strips)
        for (std::size_t k = 1; k < s.size(); ++k) {
          const Vec2 a = worldToPanel(v, s[k - 1]);
          const Vec2 b = worldToPanel(v, s[k]);
          dl->AddLine(ImVec2(a.x, a.y), ImVec2(b.x, b.y), col, 1.5f);
        }
    };
    if (show_scan_) for (const auto& p : m.scan_pts_w) {
      const auto px=worldToPanel(v,p);
      dl->AddCircleFilled(ImVec2(px.x,px.y),2,IM_COL32(200,160,255,255));
    }
    if (show_trail_) {
      const auto& path = display_.frame.trajectory;
      for (std::size_t k = 1; k < path.size(); ++k) {
        const auto a = worldToPanel(v, path[k - 1]);
        const auto b = worldToPanel(v, path[k]);
        dl->AddLine(ImVec2(a.x, a.y), ImVec2(b.x, b.y), IM_COL32(170,190,210,160), 1.5f);
      }
    }
    // Layer A: swept envelope (the CBF-protected footprint box + heading spoke),
    // faint -- rebuilt live from the current pose, so it
    // stays concentric with the solid silhouette instead of trailing at the
    // snapshot pose.
    if (show_robot_) drawStrips(robotMarkerStrips(pose, params_.robot_half_x_m,
                                 params_.robot_half_y_m),
               IM_COL32(120, 220, 255, 70));
    // Draw the chassis and wheels at measured steering angles, not command-derived angles.
    const std::array<double, 4> steer = display_.frame.steer;
    if (show_robot_) drawStrips(robotSilhouetteStrips(pose, steer, params_),
               IM_COL32(120, 220, 255, 255));
    // Draw current velocities on the position map as 0.5 s of travel.
    const ImU32 kDesCol = IM_COL32(90, 200, 255, 230);
    const ImU32 kSafeCol = IM_COL32(120, 255, 140, 230);
    auto arrowW = [&](const Vec2& from_w, const Vec2& to_w, ImU32 col) {
      if (!show_velocity_) return;
      const Vec2 a = worldToPanel(v, from_w);
      const Vec2 b = worldToPanel(v, to_w);
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double len = std::hypot(dx, dy);
      if (len < 1.0) return;  // sub-pixel: skip (a dot would read as data)
      dl->AddLine(ImVec2(a.x, a.y), ImVec2(b.x, b.y), col, 2.0f);
      const double ux = dx / len, uy = dy / len;
      const double hl = 10.0, hw = 5.0;  // arrowhead [px]
      const double bx = b.x - ux * hl, by = b.y - uy * hl;
      dl->AddTriangleFilled(ImVec2(b.x, b.y),
                            ImVec2(bx - uy * hw, by + ux * hw),
                            ImVec2(bx + uy * hw, by - ux * hw), col);
    };
    const Vec2 center{pose.x_m,pose.y_m};
    const auto& status = display_.frame.status;
    const Vec2 dv = bodyToWorldVel(status.u_des_body, pose.yaw_rad);
    const Vec2 sv = bodyToWorldVel(status.u_safe_body, pose.yaw_rad);
    arrowW(center,{center.x+0.5*dv.x,center.y+0.5*dv.y},kDesCol);
    arrowW(center,{center.x+0.5*sv.x,center.y+0.5*sv.y},kSafeCol);
    arrowW(center,{center.x+0.5*display_.frame.vel_w.vx,center.y+0.5*display_.frame.vel_w.vy},IM_COL32(240,170,255,255));
    auto landmark=[&](const char* name,const MapLandmark& marker,ImU32 col,bool goal) {
      if(!marker.drawable) return;
      const auto indicator=mapIndicator(v,marker.local,sz.x,sz.y);
      const ImVec2 p(indicator.pixel.x,indicator.pixel.y);
      if(marker.health==LandmarkHealth::kStale) col=(col & 0x00ffffffu) | (140u<<24);
      if(indicator.offscreen) {
        const double dx=p.x-v.cx_px,dy=p.y-v.cy_px,len=std::hypot(dx,dy);
        const double ux=dx/len,uy=dy/len;
        dl->AddTriangleFilled(p,ImVec2(p.x-12*ux-5*uy,p.y-12*uy+5*ux),
                              ImVec2(p.x-12*ux+5*uy,p.y-12*uy-5*ux),col);
      } else if(goal) {
        dl->AddQuadFilled(ImVec2(p.x,p.y-8),ImVec2(p.x+8,p.y),ImVec2(p.x,p.y+8),ImVec2(p.x-8,p.y),col);
      } else {
        dl->AddCircle(p,9,col,24,2); dl->AddCircleFilled(p,4,col);
      }
      char text[96];
      std::snprintf(text,sizeof(text),"%s (%.2f, %.2f)%s%s",name,marker.local.x,marker.local.y,
                    indicator.offscreen ? " off-screen" : "",health(marker.health));
      const auto ts=ImGui::CalcTextSize(text);
      const float tx=std::max(o.x+3,std::min(p.x+12,o.x+sz.x-ts.x-3));
      const float ty=std::max(o.y+3,std::min(p.y+(goal ? 12 : -22),o.y+sz.y-ts.y-3));
      dl->AddRectFilled(ImVec2(tx-2,ty-1),ImVec2(tx+ts.x+2,ty+ts.y+1),IM_COL32(16,18,24,230),3);
      dl->AddText(ImVec2(tx,ty),col,text);
    };
    landmark("Home",markers.home,IM_COL32(64,217,242,255),false);
    landmark("Goal",markers.goal,IM_COL32(255,200,70,255),true);
    // Legend (bottom-left of the map cell).
    dl->AddText(ImVec2(o.x + 6, o.y + sz.y - 30), kDesCol, "u_des");
    dl->AddText(ImVec2(o.x + 6, o.y + sz.y - 16), kSafeCol, "u_safe");
    dl->AddText(ImVec2(o.x + 6, o.y + 4), IM_COL32(160, 200, 255, 255),
                "occupancy map");
    dl->AddText(ImVec2(o.x+80,o.y+sz.y-16),IM_COL32(240,170,255,255),"measured (0.5 s arrows)");
    dl->PopClipRect();
    ImGui::EndChild();
  }

  ConsoleConfig cfg_;
  const Params& params_;
  ConsoleState state_;
  ConsoleSink sink_;
  ConsoleDisplay display_;
  bool map_follow_{true};
  bool show_cells_{true}, show_scan_{false};
  bool show_robot_{true}, show_trail_{true}, show_velocity_{true};
  bool control_stalled_{true};
  double startup_remaining_s_{0};
  Vec2 map_center_{};
  CamId selected_cam_{CamId::kFront};
  TimeNs live_tick_ns_{-1};
  std::chrono::steady_clock::time_point last_control_wall_{};
  std::array<TimeNs, kNumCams> texture_stamp_{{-1,-1,-1,-1}};
  TimeNs last_tick_ns_{0};
  float map_px_per_m_{60.0f};  // map zoom [px/m]; scroll-wheel adjusted, [15,400]
  GLFWwindow* win_{nullptr};
  ImGuiContext* imgui_ctx_{nullptr};
  std::array<unsigned, kNumCams> tex_{};
  std::array<std::size_t, kNumCams> tw_{}, th_{};
};

}  // namespace

std::unique_ptr<Console> makeConsole(const ConsoleConfig& cfg,
                                     const Params& params) {
  return std::make_unique<ImGuiConsole>(cfg, params);
}

}  // namespace omninav
