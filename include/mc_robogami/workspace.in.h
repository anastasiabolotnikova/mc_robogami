#pragma once

/** Precomputed workspaces of Robogami arms (chains of modules), header only.
 *
 * The workspace of an arm is the set of end-effector (last module's topCenter) positions it reaches within the
 * module's joint and distance limits (mc_robogami) and, for torque-limited cases, with every motor's static torque
 * within a fraction of its stall torque. A torque-limited case is made for one gravity direction in the arm base frame
 * (first module's base); pick it with caseForGravity. All positions are in the first module's base frame.
 *
 * The files (<arm>.ws, e.g. B-M-S.ws) are made by mc_robogami's workspace/scripts/robogami_workspace.py and installed
 * in Workspace::directory(). See workspace/README.md.
 *
 *   auto ws = mc_robogami::Workspace::forModules({"big", "medium", "small"});
 *   const auto & c = ws->caseForGravity(X_0_base.rotation() * Eigen::Vector3d(0, 0, -1)); // world -> base
 *   bool ok = ws->contains(c, target_in_base);
 *   mc_robogami::addWorkspaceToGui(*gui(), {"Workspace"}, ws, c.name, [&]() { return X_0_base; });
 */

#include <mc_rtc/Configuration.h>
#include <mc_rtc/gui/Polyhedron.h>
#include <mc_rtc/gui/StateBuilder.h>
#include <mc_rtc/logging.h>

#include <SpaceVecAlg/SpaceVecAlg>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace mc_robogami
{

/** One case of a workspace: no torque limit ("geometric") or the torque limit for one gravity direction */
struct WorkspaceCase
{
  std::string name;
  /** False for "geometric" */
  bool torqueLimited = false;
  /** Unit gravity direction in the arm base frame (zero for "geometric") */
  Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
  /** Workspace volume [m^3] */
  double volume = 0.0;
  /** Sampled end-effector positions on the convex hull (extreme points) */
  std::vector<Eigen::Vector3d> hullPoints;
  /** Boundary mesh for display (coarser than the grid) */
  std::vector<Eigen::Vector3d> meshVertices;
  std::vector<std::array<size_t, 3>> meshTriangles;

private:
  friend class Workspace;
  std::vector<uint8_t> occupancy_; // 1 bit per cell, C order, most significant bit first
  mutable std::vector<Eigen::Vector3d> boundary_; // centres of the boundary cells, computed on first use
};

class Workspace
{
public:
  static constexpr uint32_t Format = 1;

  /** Where the workspace files are: $MC_ROBOGAMI_WORKSPACE_DIR, or mc_robogami's install folder */
  static std::string directory()
  {
    const char * env = std::getenv("MC_ROBOGAMI_WORKSPACE_DIR");
    return env && *env ? env : "@MC_ROBOGAMI_WORKSPACE_INSTALL_DIR@";
  }

  /** {"big", "medium", "small"} (or robot module names "robogami_big"...) -> "B-M-S" */
  static std::string armName(const std::vector<std::string> & modules)
  {
    std::string name;
    for(auto m : modules)
    {
      if(m.rfind("robogami_", 0) == 0) { m = m.substr(9); }
      char c = m == "big" ? 'B' : m == "medium" ? 'M' : m == "small" ? 'S' : '?';
      if(c == '?') { mc_rtc::log::error_and_throw("[mc_robogami::Workspace] unknown module size {}", m); }
      if(!name.empty()) { name += '-'; }
      name += c;
    }
    return name;
  }

  /** Load the workspace of an arm (module sizes base to tip) from dir (default: directory()). Throws if there is
   * no file for this arm. */
  static std::shared_ptr<const Workspace> forModules(const std::vector<std::string> & modules, std::string dir = "")
  {
    if(dir.empty()) { dir = directory(); }
    return load(dir + "/" + armName(modules) + ".ws");
  }

  /** Load the workspace of a named arm of workspaces.yaml (e.g. "B-M-S-yaw60", an arm with connection yaws) from dir
   * (default: directory()). Throws if there is no file for this arm. */
  static std::shared_ptr<const Workspace> forArm(const std::string & arm, std::string dir = "")
  {
    if(dir.empty()) { dir = directory(); }
    return load(dir + "/" + arm + ".ws");
  }

  /** Load a workspace file (throws if it can't be read) */
  static std::shared_ptr<const Workspace> load(const std::string & path)
  {
    auto ws = std::shared_ptr<Workspace>(new Workspace());
    ws->read(path);
    return ws;
  }

  const std::string & path() const noexcept { return path_; }
  /** Arm name, e.g. "B-M-S" */
  const std::string & arm() const noexcept { return arm_; }
  /** Module sizes, base to tip */
  const std::vector<std::string> & modules() const noexcept { return modules_; }
  /** Per connection (module k's top to module k+1's base), the rotation about the connection axis [deg] */
  const std::vector<double> & yaw() const noexcept { return yaw_; }
  /** Grid cell size [m] */
  double voxel() const noexcept { return voxel_; }
  /** Torque limit of the torque-limited cases: fraction of the stall torque */
  double stallFraction() const noexcept { return stallFraction_; }
  /** Payload at the end-effector in the torque-limited cases [kg] */
  double payloadMass() const noexcept { return payloadMass_; }
  /** The file's full header (limits, URDF hashes, per-case summary...) */
  const mc_rtc::Configuration & header() const noexcept { return header_; }
  const std::vector<WorkspaceCase> & cases() const noexcept { return cases_; }

  const WorkspaceCase & geometric() const { return caseByName("geometric"); }

  const WorkspaceCase & caseByName(const std::string & name) const
  {
    for(const auto & c : cases_)
    {
      if(c.name == name) { return c; }
    }
    mc_rtc::log::error_and_throw("[mc_robogami::Workspace] {} has no case {} (cases: {})", arm_, name, caseList());
  }

  /** The torque-limited case whose gravity direction is within toleranceDeg of gravityInBase (any norm), or nullptr */
  const WorkspaceCase * findCase(const Eigen::Vector3d & gravityInBase, double toleranceDeg = 5.0) const
  {
    const WorkspaceCase * best = nullptr;
    double bestCos = std::cos(toleranceDeg * 3.14159265358979323846 / 180.0);
    Eigen::Vector3d g = gravityInBase.normalized();
    for(const auto & c : cases_)
    {
      if(c.torqueLimited && c.gravity.dot(g) >= bestCos)
      {
        best = &c;
        bestCos = c.gravity.dot(g);
      }
    }
    return best;
  }

  /** As findCase, but throws if there is no such case */
  const WorkspaceCase & caseForGravity(const Eigen::Vector3d & gravityInBase, double toleranceDeg = 5.0) const
  {
    if(auto c = findCase(gravityInBase, toleranceDeg)) { return *c; }
    mc_rtc::log::error_and_throw(
        "[mc_robogami::Workspace] {} has no case for gravity ({:.3f}, {:.3f}, {:.3f}) in the arm base frame within {} "
        "deg (cases: {}); add it to workspace/workspaces.yaml and regenerate",
        arm_, gravityInBase.normalized().x(), gravityInBase.normalized().y(), gravityInBase.normalized().z(),
        toleranceDeg, caseList());
  }

  /** Is the end-effector position (arm base frame) in the workspace? */
  bool contains(const WorkspaceCase & c, const Eigen::Vector3d & position) const
  {
    std::array<long, 3> ijk;
    return cell(position, ijk) && occupied(c, ijk);
  }

  /** Signed distance [m] from the position (arm base frame) to the workspace boundary: negative inside, at cell
   * resolution (to the nearest boundary cell's centre). Linear in the number of boundary cells: don't call it for
   * many points per control step. */
  double distanceToBoundary(const WorkspaceCase & c, const Eigen::Vector3d & position) const
  {
    const auto & b = boundary(c);
    double d2 = std::numeric_limits<double>::infinity();
    for(const auto & p : b) { d2 = std::min(d2, (p - position).squaredNorm()); }
    double d = std::sqrt(d2);
    return contains(c, position) ? -d : d;
  }

  /** The sampled end-effector position furthest along direction (arm base frame) */
  Eigen::Vector3d extreme(const WorkspaceCase & c, const Eigen::Vector3d & direction) const
  {
    Eigen::Vector3d best = Eigen::Vector3d::Zero();
    double bestDot = -std::numeric_limits<double>::infinity();
    for(const auto & p : c.hullPoints)
    {
      if(p.dot(direction) > bestDot)
      {
        bestDot = p.dot(direction);
        best = p;
      }
    }
    return best;
  }

  /** The lowest end-effector position, up being the upward direction in the arm base frame (-gravity) */
  Eigen::Vector3d lowestPoint(const WorkspaceCase & c, const Eigen::Vector3d & up) const { return extreme(c, -up); }

private:
  Workspace() = default;

  std::string path_;
  std::string arm_;
  std::vector<std::string> modules_;
  std::vector<double> yaw_;
  double voxel_ = 0.0;
  double stallFraction_ = 0.0;
  double payloadMass_ = 0.0;
  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  std::array<long, 3> shape_ = {0, 0, 0};
  mc_rtc::Configuration header_;
  std::vector<WorkspaceCase> cases_;

  std::string caseList() const
  {
    std::string s;
    for(const auto & c : cases_) { s += (s.empty() ? "" : ", ") + c.name; }
    return s;
  }

  bool cell(const Eigen::Vector3d & p, std::array<long, 3> & ijk) const
  {
    for(int a = 0; a < 3; ++a)
    {
      ijk[a] = static_cast<long>(std::floor((p[a] - origin_[a]) / voxel_));
      if(ijk[a] < 0 || ijk[a] >= shape_[a]) { return false; }
    }
    return true;
  }

  bool occupied(const WorkspaceCase & c, const std::array<long, 3> & ijk) const
  {
    size_t i = static_cast<size_t>((ijk[0] * shape_[1] + ijk[1]) * shape_[2] + ijk[2]);
    return (c.occupancy_[i >> 3] >> (7 - (i & 7))) & 1;
  }

  const std::vector<Eigen::Vector3d> & boundary(const WorkspaceCase & c) const
  {
    if(!c.boundary_.empty()) { return c.boundary_; }
    for(long i = 0; i < shape_[0]; ++i)
    {
      for(long j = 0; j < shape_[1]; ++j)
      {
        for(long k = 0; k < shape_[2]; ++k)
        {
          if(!occupied(c, {i, j, k})) { continue; }
          bool edge = false;
          for(int a = 0; a < 3 && !edge; ++a)
          {
            for(int s : {-1, 1})
            {
              std::array<long, 3> n = {i, j, k};
              n[a] += s;
              if(n[a] < 0 || n[a] >= shape_[a] || !occupied(c, n))
              {
                edge = true;
                break;
              }
            }
          }
          if(edge) { c.boundary_.push_back(origin_ + (Eigen::Vector3d(i, j, k) + Eigen::Vector3d::Constant(0.5)) * voxel_); }
        }
      }
    }
    return c.boundary_;
  }

  void read(const std::string & path)
  {
    path_ = path;
    std::ifstream in(path, std::ios::binary);
    if(!in)
    {
      mc_rtc::log::error_and_throw("[mc_robogami::Workspace] cannot open {} (generate it with mc_robogami's "
                                   "workspace/scripts/robogami_workspace.py build)",
                                   path);
    }
    std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t at = 0;
    auto take = [&](size_t n) -> const char *
    {
      if(at + n > data.size()) { mc_rtc::log::error_and_throw("[mc_robogami::Workspace] {} is truncated", path); }
      const char * p = data.data() + at;
      at += n;
      return p;
    };
    if(std::memcmp(take(8), "RBGMWS\0\0", 8) != 0)
    {
      mc_rtc::log::error_and_throw("[mc_robogami::Workspace] {} is not a workspace file", path);
    }
    auto u32 = [&]()
    {
      uint32_t v;
      std::memcpy(&v, take(4), 4); // little endian, as the generator writes it
      return v;
    };
    uint32_t format = u32();
    if(format != Format)
    {
      mc_rtc::log::error_and_throw("[mc_robogami::Workspace] {} has format {}, this mc_robogami reads format {}: "
                                   "regenerate it",
                                   path, format, Format);
    }
    uint32_t hlen = u32();
    header_ = mc_rtc::Configuration::fromData(std::string(take(hlen), hlen));
    arm_ = static_cast<std::string>(header_("arm"));
    modules_ = header_("modules");
    yaw_ = header_.has("yaw") ? header_("yaw").operator std::vector<double>()
                              : std::vector<double>(modules_.size() > 0 ? modules_.size() - 1 : 0, 0.0);
    voxel_ = header_("voxel");
    stallFraction_ = header_("stall_fraction");
    payloadMass_ = header_("payload_mass");
    origin_ = header_("origin").operator Eigen::Vector3d();
    std::vector<long> shape = header_("shape");
    shape_ = {shape.at(0), shape.at(1), shape.at(2)};
    size_t nCells = static_cast<size_t>(shape_[0] * shape_[1] * shape_[2]);
    auto cases = header_("cases");
    for(size_t ci = 0; ci < cases.size(); ++ci)
    {
      auto h = cases[ci];
      WorkspaceCase c;
      c.name = static_cast<std::string>(h("name"));
      c.torqueLimited = c.name != "geometric";
      if(c.torqueLimited) { c.gravity = h("gravity").operator Eigen::Vector3d().normalized(); }
      c.volume = static_cast<double>(h("volume_cm3")) * 1e-6;
      size_t nb = (nCells + 7) / 8;
      const char * occ = take(nb);
      c.occupancy_.assign(occ, occ + nb);
      size_t nh = h("hull_points"), nv = h("mesh_vertices"), nt = h("mesh_triangles");
      const char * hp = take(nh * 3 * sizeof(double));
      c.hullPoints.resize(nh);
      for(size_t i = 0; i < nh; ++i)
      {
        double v[3];
        std::memcpy(v, hp + i * 3 * sizeof(double), sizeof(v));
        c.hullPoints[i] = {v[0], v[1], v[2]};
      }
      const char * vp = take(nv * 3 * sizeof(float));
      c.meshVertices.resize(nv);
      for(size_t i = 0; i < nv; ++i)
      {
        float v[3];
        std::memcpy(v, vp + i * 3 * sizeof(float), sizeof(v));
        c.meshVertices[i] = {v[0], v[1], v[2]};
      }
      const char * tp = take(nt * 3 * sizeof(uint32_t));
      c.meshTriangles.resize(nt);
      for(size_t i = 0; i < nt; ++i)
      {
        uint32_t t[3];
        std::memcpy(t, tp + i * 3 * sizeof(uint32_t), sizeof(t));
        c.meshTriangles[i] = {t[0], t[1], t[2]};
      }
      cases_.push_back(std::move(c));
    }
    if(at != data.size()) { mc_rtc::log::error_and_throw("[mc_robogami::Workspace] {} has trailing data", path); }
  }
};

/** Show a case's boundary mesh in the GUI (transparent), placed at basePose (the first module's base pose in the
 * world). Replaces an element of the same name. */
inline void addWorkspaceToGui(mc_rtc::gui::StateBuilder & gui,
                              const std::vector<std::string> & category,
                              std::shared_ptr<const Workspace> ws,
                              const std::string & caseName,
                              std::function<sva::PTransformd()> basePose,
                              const mc_rtc::gui::Color & color = mc_rtc::gui::Color(0.2, 0.6, 1.0, 0.25),
                              const std::string & name = "Workspace")
{
  const WorkspaceCase * c = &ws->caseByName(caseName);
  mc_rtc::gui::PolyhedronConfig style;
  style.triangle_color = color;
  style.use_triangle_color = true;
  style.show_edges = false;
  style.show_vertices = false;
  gui.removeElement(category, name);
  gui.addElement(category, mc_rtc::gui::Polyhedron(
                               name, style,
                               [ws, c, basePose]()
                               {
                                 const sva::PTransformd X_0_base = basePose();
                                 std::vector<Eigen::Vector3d> world;
                                 world.reserve(c->meshVertices.size());
                                 for(const auto & v : c->meshVertices)
                                 {
                                   world.push_back((sva::PTransformd(v) * X_0_base).translation());
                                 }
                                 return world;
                               },
                               [ws, c]() { return c->meshTriangles; }));
}

} // namespace mc_robogami
