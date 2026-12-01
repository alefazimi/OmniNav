#pragma once

#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace omninav {

// Read-only planar evaluation geometry for the static jungle primitives. Use
// the SAME calibrated, oriented swept footprint in every arm. A disk/capsule
// is a point/segment dilated by r. Ellipses use a circumscribed 128-gon
// (conservative distance error <= max_axis*(sec(pi/128)-1)).
class JungleClearance {
  struct P { double x, y; };
  struct Obstacle {
    std::vector<P> vertices;  // point, segment or CCW polygon
    double pad = 0, xmin, xmax, ymin, ymax;
  };
  std::vector<Obstacle> obstacles_;
  double ax_, ay_, minimum_ = std::numeric_limits<double>::infinity();
  static double cross(P a, P b, P p) { return (b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x); }
  static double pointSegment(P p, P a, P b) {
    double x=b.x-a.x, y=b.y-a.y, n=x*x+y*y;
    double t=n ? std::clamp(((p.x-a.x)*x+(p.y-a.y)*y)/n, 0., 1.) : 0;
    return std::hypot(p.x-a.x-t*x, p.y-a.y-t*y);
  }
  double segmentBox(P a, P b) const {
    double x=(a.x+b.x)/2, y=(a.y+b.y)/2, dx=(b.x-a.x)/2, dy=(b.y-a.y)/2;
    // Separating axes for a segment and an axis-aligned rectangle.
    if (std::abs(x)<=ax_+std::abs(dx) && std::abs(y)<=ay_+std::abs(dy) &&
        std::abs(dx*y-dy*x)<=ax_*std::abs(dy)+ay_*std::abs(dx)) return 0;
    auto gap = [&](P p) { return std::hypot(std::max(0., std::abs(p.x)-ax_),
                                            std::max(0., std::abs(p.y)-ay_)); };
    double d=std::min(gap(a),gap(b));
    for (double cx : {-ax_,ax_}) for (double cy : {-ay_,ay_})
      d=std::min(d,pointSegment({cx,cy},a,b));
    return d;
  }
 public:
  JungleClearance(const mjModel* m, const mjData* d, double ax, double ay) : ax_(ax), ay_(ay) {
    const int floor=mj_name2id(m,mjOBJ_GEOM,"floor"), base=mj_name2id(m,mjOBJ_BODY,"base_link");
    if (floor<0 || base<0) throw std::invalid_argument("evaluation needs floor and base_link");
    for (int g=0; g<m->ngeom; ++g) {
      if (g==floor || !(m->geom_contype[g] || m->geom_conaffinity[g])) continue;
      if (m->body_rootid[m->geom_bodyid[g]]==base) continue;
      if (m->geom_bodyid[g]) throw std::invalid_argument("evaluation requires static world obstacles");
      const auto* pos=d->geom_xpos+3*g; const auto* R=d->geom_xmat+9*g; const auto* s=m->geom_size+3*g;
      const auto type=m->geom_type[g];
      Obstacle o{};
      auto vertex=[&](double x,double y,double z) {
        o.vertices.push_back({pos[0]+R[0]*x+R[1]*y+R[2]*z, pos[1]+R[3]*x+R[4]*y+R[5]*z});
      };
      if (type==mjGEOM_CAPSULE) {
        vertex(0,0,-s[1]); vertex(0,0,s[1]); o.pad=s[0];
      } else if (type==mjGEOM_SPHERE || (type==mjGEOM_CYLINDER && std::abs(R[8]-1)<1e-9)) {
        vertex(0,0,0); o.pad=s[0];
      } else if (type==mjGEOM_BOX && std::abs(R[8]-1)<1e-9) {
        vertex(-s[0],-s[1],0); vertex(s[0],-s[1],0); vertex(s[0],s[1],0); vertex(-s[0],s[1],0);
      } else if (type==mjGEOM_ELLIPSOID && std::abs(R[8]-1)<1e-9) {
        constexpr int n=128; const double pi=std::acos(-1.), scale=1/std::cos(pi/n);
        for (int j=0;j<n;++j) vertex(scale*s[0]*std::cos(2*pi*j/n),scale*s[1]*std::sin(2*pi*j/n),0);
      } else throw std::invalid_argument("unsupported evaluation obstacle or tilt");
      auto p=o.vertices.front(); o.xmin=o.xmax=p.x; o.ymin=o.ymax=p.y;
      for (auto q:o.vertices) {
        o.xmin=std::min(o.xmin,q.x); o.xmax=std::max(o.xmax,q.x);
        o.ymin=std::min(o.ymin,q.y); o.ymax=std::max(o.ymax,q.y);
      }
      obstacles_.push_back(std::move(o));
    }
    if (obstacles_.empty()) throw std::invalid_argument("empty evaluation geometry");
  }
  double sample(const mjData* d) {
    const auto* q=d->qpos; const double yaw=std::atan2(2*(q[3]*q[6]+q[4]*q[5]),1-2*(q[5]*q[5]+q[6]*q[6]));
    const double c=std::cos(yaw), s=std::sin(yaw), rx=std::abs(c)*ax_+std::abs(s)*ay_, ry=std::abs(s)*ax_+std::abs(c)*ay_;
    auto local=[&](P p) { return P{c*(p.x-q[0])+s*(p.y-q[1]), -s*(p.x-q[0])+c*(p.y-q[1])}; };
    for (const auto& o:obstacles_) {
      double bound=minimum_+o.pad;
      if (o.xmin-q[0]-rx>=bound || q[0]-rx-o.xmax>=bound || o.ymin-q[1]-ry>=bound || q[1]-ry-o.ymax>=bound) continue;
      bool inside=o.vertices.size()>2;
      P a=local(o.vertices.back());
      for (P v:o.vertices) {
        P b=local(v); inside &= cross(a,b,{0,0})>=0;
        minimum_=std::min(minimum_,std::max(0.,segmentBox(a,b)-o.pad)); a=b;
      }
      if (inside) minimum_=0;
    }
    return minimum_;
  }
};
} // namespace omninav