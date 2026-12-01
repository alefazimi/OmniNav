#include "viz/console_widgets.h"
#include "viz/console_geom.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace omninav {
void consoleMotion(const ConsoleSnapshot& f) {
  ImGui::TextUnformatted("MOTION | command pipeline and feedback");
  const auto& s = f.status;
  const Vec2 measured = worldToBody({f.vel_w.vx, f.vel_w.vy}, f.pose.yaw_rad);
  ImGui::TextUnformatted("Body-frame velocities; no display deadband");
  if (ImGui::BeginTable("motion_values",4,ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH)) {
    ImGui::TableSetupColumn("Stage"); ImGui::TableSetupColumn("vx [m/s]");
    ImGui::TableSetupColumn("vy [m/s]"); ImGui::TableSetupColumn("yaw [rad/s]");
    ImGui::TableHeadersRow();
    auto row=[&](const char* name, const Twist2& u, bool present) {
      ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(name);
      for(double value : {u.vx,u.vy,u.w}) {
        ImGui::TableNextColumn();
        if(present) ImGui::Text("% .6g",value); else ImGui::TextDisabled("missing/stale");
      }
    };
    row("Nominal",s.u_raw_body,f.t_ns>=0);
    row("CBF input",s.u_des_body,f.t_ns>=0);
    row("Filtered",s.u_safe_body,f.t_ns>=0);
    row("Executed",f.flow.executed_body,f.t_ns>=0 && f.flow.t_ns==f.t_ns);
    row("Measured",{measured.x,measured.y,f.vel_w.w},f.t_ns>=0);
    ImGui::EndTable();
  }
  ImGui::TextWrapped("Executed: post-gate firmware command, not measured motion.");
  // Annotation only, never a numeric substitution. Mirrors firmware hold bands.
  if (std::hypot(s.u_safe_body.vx, s.u_safe_body.vy) < 0.02 && std::abs(s.u_safe_body.w) < 0.05)
    ImGui::TextWrapped("Below firmware hold bands (0.02 m/s, 0.05 rad/s)");
  else
    ImGui::Dummy(ImVec2(0, ImGui::GetTextLineHeight())); // keep steering at a fixed position
  ImGui::Text("Actual steering [deg]%s", f.steer_t_ns<0 ? " MISSING" :
      consoleStale(f.t_ns,f.steer_t_ns,secondsToNs(0.5)) ? " STALE" : "");
  if(ImGui::BeginTable("steering_angles",4,ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH)) {
    for(const char* name : {"FL","FR","BL","BR"}) ImGui::TableSetupColumn(name);
    ImGui::TableHeadersRow(); ImGui::TableNextRow();
    for(double angle : f.steer) {
      ImGui::TableNextColumn();
      if(f.steer_t_ns>=0) ImGui::Text("%.1f",angle*180/3.141592653589793);
      else ImGui::TextDisabled("missing");
    }
    ImGui::EndTable();
  }
}

void consoleFlow(const ConsoleSnapshot& f) {
  const auto& flow=f.flow;
  const auto& d=flow.tracking;
  const bool fresh=flow.t_ns==f.t_ns;
  const bool tracking=fresh && flow.navigation && trackingFresh(d,f.t_ns);
  ImGui::TextUnformatted("CONTROL FLOW | read-only overview");
  ImGui::TextWrapped("%s", flow.navigation ? (d.status[0] ? d.status.data() : "Waiting for navigator status")
                                             : "Teleop: path tracking inactive");
  const ImVec2 o=ImGui::GetCursorScreenPos();
  const float width=std::max(300.0f,ImGui::GetContentRegionAvail().x);
  const float cell=(width-32)/3, height=48, gap=18;
  auto* dl=ImGui::GetWindowDrawList();
  const ImU32 cyan=IM_COL32(90,200,255,255), green=IM_COL32(120,255,140,255),
              gold=IM_COL32(255,200,70,255), gray=IM_COL32(130,140,155,255);
  auto point=[&](int index) {
    return ImVec2(o.x+(index<3 ? index : 5-index)*(cell+16),o.y+(index<3 ? 0 : height+gap));
  };
  const char* labels[]={"Path / teleop", "Lyapunov follower", "Input shaping", "CBF filter", "Execution gate", "Firmware / plant"};
  char details[6][80];
  std::snprintf(details[0],80,"%s",flow.navigation ? (tracking ? "known-free path" : "waiting / stopped") : "body intent");
  std::snprintf(details[1],80,"%s",tracking ? "-sat(vmax, k e)" : "inactive / stale");
  std::snprintf(details[2],80,"watchdog / cap / slew");
  std::snprintf(details[3],80,"%s | delta %.3f",consoleModeName(f.status.mode),f.status.intervention_mps);
  std::snprintf(details[4],80,"%s",!fresh ? "telemetry missing" : flow.gate_stopped ? "STOP / zero output" : "pass filtered");
  std::snprintf(details[5],80,"measured %.3f m/s",std::hypot(f.vel_w.vx,f.vel_w.vy));
  for(int i=0;i<6;++i) {
    const auto p=point(i);
    const ImU32 color=!fresh ? gray : i==1 ? (tracking ? cyan : gray) : i==3 ? (f.status.mode>=2 ? gold : green)
                               : i==4 ? (flow.gate_stopped ? gold : green) : cyan;
    dl->AddRectFilled(p,ImVec2(p.x+cell,p.y+height),IM_COL32(24,29,39,255),5);
    dl->AddRect(p,ImVec2(p.x+cell,p.y+height),color,5);
    dl->AddText(ImVec2(p.x+7,p.y+6),color,labels[i]);
    dl->AddText(ImVec2(p.x+7,p.y+27),gray,details[i]);
    if(i<5) {
      const auto next=point(i+1);
      ImVec2 a,b;
      if(i==2) { a={p.x+cell/2,p.y+height}; b={a.x,next.y}; }
      else if(i<2) { a={p.x+cell,p.y+height/2}; b={next.x,next.y+height/2}; }
      else { a={p.x,p.y+height/2}; b={next.x+cell,next.y+height/2}; }
      dl->AddLine(a,b,gray,2);
      const float dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
      if(len>0) dl->AddTriangleFilled(b,ImVec2(b.x-7*dx/len+4*dy/len,b.y-7*dy/len-4*dx/len),
                                      ImVec2(b.x-7*dx/len-4*dy/len,b.y-7*dy/len+4*dx/len),gray);
    }
  }
  ImGui::Dummy(ImVec2(width,2*height+gap));
  ImGui::TextWrapped("Feedback: measured wheel joints -> encoder odom -> localization / follower. Depth -> local obstacle map -> CBF; depth + odom -> SLAM / global planner.");
  ImGui::TextDisabled("No smoothing after CBF. Console is a read-only tap.");
}

void consoleHealthStrip(const ConsoleSnapshot& f) {
  const auto& s=f.status;
  const bool fresh=f.flow.t_ns==f.t_ns;
  ImGui::Text("%s | %s | command %s | gate %s | local map %.0f ms | drops %llu/%llu/%llu",
              consoleModeName(s.mode), f.flow.navigation ? "NAV" : "TELEOP",
              s.have_command ? "fresh" : "expired", !fresh ? "unknown" : f.flow.gate_stopped ? "STOP" : "pass",
              s.map_age_ms,(unsigned long long)s.queue_drops,(unsigned long long)s.frames_dropped_no_pose,
              (unsigned long long)s.frames_dropped_bad_size);
  if(s.map_points) ImGui::Text("Signed barrier h_min %.3f m (not clearance) | CBF intervention %.3f m/s | tracking %s",
      s.h_min_m,s.intervention_mps, fresh && f.flow.navigation && trackingFresh(f.flow.tracking,f.t_ns) ? "active" : "inactive/stale");
  else ImGui::TextUnformatted("Barrier unavailable: no local obstacle points | upstream health: see navigator status above");
}
}  // namespace omninav
