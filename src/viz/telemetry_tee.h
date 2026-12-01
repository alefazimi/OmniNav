#pragma once

// Forward hooks to borrowed sinks; children must outlive the tee.

#include "viz/telemetry.h"

#include <vector>

namespace omninav {

class TelemetryTee final : public Telemetry {
 public:
  explicit TelemetryTee(std::vector<Telemetry*> children)
      : children_(std::move(children)) {}

  void setTickTime(TimeNs t) override {
    for (auto* c : children_) if (c) c->setTickTime(t);
  }
  void logState(const Pose2& p, const Twist2& v) override {
    for (auto* c : children_) if (c) c->logState(p, v);
  }
  void logControl(const Twist2& ud, const Twist2& us, double h, double iv,
                  int m) override {
    for (auto* c : children_) if (c) c->logControl(ud, us, h, iv, m);
  }
  void logQpDiag(double s, double sl, int a, double md, std::uint64_t f,
                 std::uint64_t sd) override {
    for (auto* c : children_) if (c) c->logQpDiag(s, sl, a, md, f, sd);
  }
  void logCbfView(const CbfVizData& d, TimeNs t) override {
    for (auto* c : children_) if (c) c->logCbfView(d, t);
  }
  void logStatus(const Status& s) override {
    for (auto* c : children_) if (c) c->logStatus(s);
  }
  void logFlow(const Flow& f) override {
    for (auto* c : children_) if (c) c->logFlow(f);
  }
  void logTickTiming(double t, double f, double p) override {
    for (auto* c : children_) if (c) c->logTickTiming(t, f, p);
  }
  void logDepthCbTiming(double us) override {
    for (auto* c : children_) if (c) c->logDepthCbTiming(us);
  }
  void logWorkerTiming(double f, double p, double i, double l) override {
    for (auto* c : children_) if (c) c->logWorkerTiming(f, p, i, l);
  }
  void logCpuCallback(double b, double pc) override {
    for (auto* c : children_) if (c) c->logCpuCallback(b, pc);
  }
  void logCpuWorker(double b) override {
    for (auto* c : children_) if (c) c->logCpuWorker(b);
  }
  void logQueueDrops(std::uint64_t d) override {
    for (auto* c : children_) if (c) c->logQueueDrops(d);
  }
  void logFramesDroppedNoPose(std::uint64_t n) override {
    for (auto* c : children_) if (c) c->logFramesDroppedNoPose(n);
  }
  void logFramesDroppedBadSize(std::uint64_t n) override {
    for (auto* c : children_) if (c) c->logFramesDroppedBadSize(n);
  }
  void logDepthImage(CamId cam, const float* d, std::size_t w, std::size_t h,
                     TimeNs t) override {
    for (auto* c : children_) if (c) c->logDepthImage(cam, d, w, h, t);
  }
  void logObstacleView(CamId cam, const float* d, std::size_t w,
                       std::size_t h, TimeNs t) override {
    for (auto* c : children_) if (c) c->logObstacleView(cam, d, w, h, t);
  }
  void logScanPts(const std::vector<Vec2>& p, CamId cam, TimeNs t) override {
    for (auto* c : children_) if (c) c->logScanPts(p, cam, t);
  }
  void logMapSnapshot(const std::vector<Vec2>& p, std::size_t oc,
                      TimeNs t) override {
    for (auto* c : children_) if (c) c->logMapSnapshot(p, oc, t);
  }
  void logClearedCells(std::size_t n, TimeNs t) override {
    for (auto* c : children_) if (c) c->logClearedCells(n, t);
  }
  void logWorldStrips2D(const char* path,
                        const std::vector<std::vector<Vec2>>& s,
                        std::uint32_t rgba, TimeNs t) override {
    for (auto* c : children_) if (c) c->logWorldStrips2D(path, s, rgba, t);
  }
  void logSteerAngles(const std::array<double, 4>& steer_rad) override {
    for (auto* c : children_) if (c) c->logSteerAngles(steer_rad);
  }

 private:
  std::vector<Telemetry*> children_;
};

}  // namespace omninav
