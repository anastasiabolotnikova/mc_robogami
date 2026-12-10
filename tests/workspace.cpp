// Every shipped workspace (workspace/data/*.ws) reads, was made with the limits of robogami.h, and is consistent:
// the torque-limited cases lie inside the geometric one, the extreme points are inside, the meshes are valid.
#include <algorithm>
#include <mc_robogami/workspace.h>

#include "robogami.h"

#include <filesystem>
#include <iostream>

int main(int argc, char * argv[])
{
  if(argc < 2) { return 2; }
  using RM = mc_robots::RobogamiRobotModule;
  int failures = 0, files = 0;
  auto fail = [&](const std::string & what)
  {
    std::cerr << "FAIL " << what << "\n";
    ++failures;
  };
  for(const auto & entry : std::filesystem::directory_iterator(argv[1]))
  {
    if(entry.path().extension() != ".ws") { continue; }
    ++files;
    auto ws = mc_robogami::Workspace::load(entry.path().string());
    const auto & arm = ws->arm();
    // The name is the modules' (B-M-S), followed by a suffix (B-M-S-yaw60) when a connection is turned
    const auto base = mc_robogami::Workspace::armName(ws->modules());
    bool turned = std::any_of(ws->yaw().begin(), ws->yaw().end(), [](double y) { return y != 0.0; });
    if(turned ? arm.rfind(base + "-", 0) != 0 : arm != base) { fail(arm + ": arm name does not match its modules"); }
    if(ws->yaw().size() + 1 != ws->modules().size()) { fail(arm + ": one yaw per connection expected"); }
    auto lim = ws->header()("limits");
    if(static_cast<double>(lim("sDistMin")) != RM::sDistMin || static_cast<double>(lim("maxDistTipFraction")) != RM::maxDistTipFraction
       || static_cast<double>(lim("sDistTopMotor")) != RM::sDistTopMotor)
    {
      fail(arm + ": made with other limits than robogami.h: regenerate (workspace/scripts/robogami_workspace.py build)");
    }
    const auto & geo = ws->geometric();
    for(const auto & c : ws->cases())
    {
      size_t outside = 0;
      for(const auto & p : c.hullPoints)
      {
        outside += !ws->contains(c, p) || !ws->contains(geo, p);
      }
      if(c.hullPoints.empty() || outside) { fail(arm + "/" + c.name + ": hull points missing or outside"); }
      for(const auto & t : c.meshTriangles)
      {
        for(auto i : t)
        {
          if(i >= c.meshVertices.size()) { fail(arm + "/" + c.name + ": mesh index out of range"); }
        }
      }
      Eigen::Vector3d top = ws->extreme(c, Eigen::Vector3d::UnitZ());
      if(ws->distanceToBoundary(c, top) > 0 || ws->distanceToBoundary(c, top + Eigen::Vector3d(0, 0, 0.1)) < 0.09)
      {
        fail(arm + "/" + c.name + ": distanceToBoundary inconsistent");
      }
      if(c.torqueLimited && &ws->caseForGravity(9.81 * c.gravity) != &c) { fail(arm + "/" + c.name + ": caseForGravity"); }
      std::cout << arm << "/" << c.name << ": " << c.volume * 1e6 << " cm3, " << c.hullPoints.size() << " hull points, "
                << c.meshTriangles.size() << " triangles\n";
    }
  }
  if(!files) { fail("no workspace file"); }
  return failures ? 1 : 0;
}
