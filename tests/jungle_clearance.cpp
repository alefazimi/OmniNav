#include "app/jungle_clearance.h"
#include "app/contact_observer.h"
#include <iostream>
#include <string>

static bool primitiveGap(const char* geom, double expected, double tol = 1e-8) {
  const std::string xml = std::string("<mujoco><worldbody><geom name='floor' type='plane' size='4 4 .1'/>") +
      geom + "<body name='base_link'><freejoint/><geom size='.2'/></body></worldbody></mujoco>";
  char err[256]; mjSpec* spec=mj_parseXMLString(xml.c_str(), nullptr, err, sizeof(err));
  if (!spec) return false;
  mjModel* m=mj_compile(spec,nullptr); mj_deleteSpec(spec); if (!m) return false;
  mjData* d=mj_makeData(m); mj_forward(m,d);
  const double gap=omninav::JungleClearance(m,d,.5,.2).sample(d);
  mj_deleteData(d); mj_deleteModel(m);
  if (std::abs(gap-expected)<=tol) return true;
  std::cerr << geom << ": expected " << expected << " got " << gap << '\n'; return false;
}

// Known surface gaps (not base-center distances), filtered visuals, floor,
// rotated footprint, and multiple contacts counted at most once per tick.
int main(int argc, char** argv) {
  char error[512];
  mjSpec* s = mj_parseXMLString(R"(<mujoco><worldbody>
    <geom name="floor" type="plane" size="5 5 .1"/>
    <geom pos="2 0 .1" type="box" size=".25 1 .1"/>
    <geom pos="0 0 .1" size=".4" contype="0" conaffinity="0"/>
    <body name="base_link" pos="0 0 .09"><freejoint/>
      <geom type="box" size=".5 .2 .1"/></body></worldbody></mujoco>)", nullptr,error,sizeof(error));
  if (!s) { std::cerr << error; return 1; }
  mjModel* m = mj_compile(s,nullptr); mj_deleteSpec(s);
  if (!m) return 1;
  mjData* d = mj_makeData(m); mj_forward(m,d);
  omninav::JungleClearance obs(m,d,.5,.2); omninav::ContactObserver ct(m);
  auto check = [&](double expected, int contacts) {
    mj_forward(m,d); ct.sample(m,d);
    const double got = obs.sample(d);
    if (std::abs(got-expected)>1e-6 || ct.samples()!=static_cast<unsigned>(contacts)) {
      std::cerr << "expected gap " << expected << ", got " << got << "; contacts " << ct.samples() << '\n';
      return false;
    }
    return true;
  };
  bool ok = check(1.25,0);
  ok &= primitiveGap("<geom type='cylinder' pos='1.5 1.2 .5' size='.2 .5'/>", std::sqrt(2.)-.2);
  ok &= primitiveGap("<geom type='capsule' fromto='-1 1 .2 1 1 .2' size='.2'/>", .6);
  ok &= primitiveGap("<geom type='ellipsoid' pos='2 0 .2' size='.4 .3 .2'/>", 1.1, .0002);
  ok &= primitiveGap("<geom type='box' size='2 2 .5'/>", 0); // footprint entirely contained
  d->qpos[0]=1.; d->qpos[3]=d->qpos[6]=std::sqrt(.5); // yaw 90, gap=1.75-1-.2
  ok &= check(.55,0);
  d->qpos[0]=0.; ok &= check(.55,0); // running minimum, not instantaneous
  d->qpos[0]=1.56; ok &= check(0.,1);
  mj_deleteData(d); mj_deleteModel(m);
  // Integration regression: the known-clear spawn in the actual mixed-primitive
  // jungle must NOT read as overlap (or infinity) at reset.
  if (argc != 2) return 1;
  m=mj_loadXML(argv[1],nullptr,error,sizeof(error)); if (!m) return 1;
  d=mj_makeData(m); d->qpos[0]=-14.; d->qpos[1]=3.; mj_forward(m,d);
  double spawn=omninav::JungleClearance(m,d,.375,.315).sample(d);
  std::cout << "jungle spawn clearance: " << spawn << " m\n";
  mj_deleteData(d); mj_deleteModel(m); return ok && spawn>1.0 && spawn<6. ? 0 : 1;
}