# Arm workspaces

Precomputed workspaces of Robogami arms (chains of modules, base to tip), for controllers
(`<mc_robogami/workspace.h>`) and Python (`scripts/robogami_workspace.py`).

## What is computed

A configuration of an arm is feasible when:

| Feasibility | Condition |
|---|---|
| kinematic | each module's leg chains close, joints within their limits (URDF; the three top hinges within `l1topBase`'s range, as the robot module sets them), at least `joint_security_fraction` (1 %) of each range away from them |
| geometric | leg corner distances within `sDistMin` and `2 · tip length · maxDistTipFraction`, top plate `sDistTopMotor` above the motor boxes |
| mechanical | every motor's static torque (own weight, modules above, payload) within `stall_fraction` of its stall torque |

The limits are read from `../src/robogami.h`, so they can't drift from the robot module's. The 1 % joint margin is the
security distance of the controllers' kinematics damper (`[0.1, 0.01, 0.5]` in the robogami controllers): a
controller setting, in `workspaces.yaml`.

The workspace is the set of end-effector (last module's `topCenter`) positions of feasible configurations: a voxel
grid in the first module's base frame. Each arm has the case `geometric` (no torque limit) and one torque-limited case
per gravity direction in `workspaces.yaml`:

| Case | Gravity in the base frame | Mount |
|---|---|---|
| `x_up` | (−1, 0, 0) | base x axis up: torso `Front` mount with the torso upright, outer side of the shin |
| `x_up_tilt45` | (−0.707, 0, 0.707) | torso `Front` mount, torso leaning 45° forward |
| `z_up` | (0, 0, −1) | arm standing on its base |

Volumes (cm³, 30 % of stall, no payload, 1 % joint margin):

| Arm | geometric | `x_up` | `x_up_tilt45` | `z_up` |
|---|---|---|---|---|
| B | 79 | 79 | 79 | 79 |
| B-M | 3531 | 3531 | 3531 | 3531 |
| B-M-S | 26184 | 26184 | 26184 | 26184 |
| B-M-M-S | 106619 | 98665 | 98572 | 97935 |
| B-M-S-yaw60 | 29133 | 29133 | 29133 | 29133 |
| B-M-S-yaw30-30 | 28503 | 28503 | 28503 | 28503 |

Only B-M-M-S is torque-limited at 30 % of stall.

**Turned connections.** An arm's `yaw` in `workspaces.yaml` turns each module on the one below about the connection
axis (deg, one per connection; default 0). The arm is named after its modules with a suffix, e.g. `B-M-S-yaw60`
(`yaw: [60, 0]`). The motors are 120° apart and the module is mirror-symmetric, so a connection's yaw matters from
0° to 60°. For B-M-S:

- Big to medium matters: the volume grows steadily up to 60° (+11.3%). The medium module then bends into the gaps
  between the big one's three lobes, so the workspace is rounder.
- Medium to small adds at most 0.5%.
- At 60°, 691 cm³ of the B-M-S workspace (2.6%) is lost and 2781 cm³ gained (cells more than one cell outside the
  other workspace).
  - Lost: the tips of its three bottom lobes, close to the base level and far out (81–161 mm above the base, 154–236 mm
    from the axis). The lowest point rises from 81 to 113 mm.
  - Gained: between the lobes, 120–190 mm up.
- `workspace_robogami_controller` confirms it in mc_rtc. With `connectionYawDeg: [60, 0]` it reaches all 15 targets
  inside and none of the 15 outside. It also reaches all 15 targets that only the turned arm's workspace has, which the
  unturned arm misses by 19–37 mm.
- `B-M-S-yaw30-30` (`yaw: [30, 30]`): 28503 cm³ (+8.9%). It gains 1943 cm³ between the lobes (120–200 mm up) and
  loses 365 cm³ of the lobe tips, half as much as at 60°: the lowest point rises from 81 to 97 mm. No collisions between
  modules. In mc_rtc it reaches all 15 targets inside (0.2 mm) and none of the 15 outside (20–25 mm short).

Controllers must stack the modules with the same yaw as the workspace (`yaw()` in C++).

The study (sampled with 300 000 samples, about 1 % below a full build):

| Step | Script | Result |
|---|---|---|
| volume vs yaw | `scripts/yaw_sweep.py --yaws "0,0;60,0;..."` | `results/B-M-S_yaw_sweep.csv` |
| collisions between modules | `scripts/module_collisions.py --yaws "0,0;60,0"` (mc_rtc's venv: sch) | `results/B-M-S_module_collisions.txt` |
| lost / gained regions | `scripts/compare_workspaces.py` | `results/B-M-S-yaw60_vs_B-M-S.txt` |

Controllers pick a case from their mount's gravity direction (`caseForGravity`, 5° tolerance). Another mount needs
another case: add it to `workspaces.yaml` and regenerate.

**Sampling.** Each module size's motor grid (25 points per motor) is solved once (closed chains, limits, statics;
cached in `cache/`). Arm configurations are random combinations plus every "all modules bent alike" combination. The
boundary is then grown by perturbing boundary configurations by one grid step, until a round adds fewer than 0.2 %
new cells. `workspace_robogami_controller` checks the model against mc_rtc: it drives the arm to targets just inside
and just outside the boundary.

## Data

`data/<arm>.ws` (C++), `.npz` (Python: also end-effector directions per cell and sampled configurations), `.json`
(summary: limits, URDF hashes, volumes, extreme points per case), `.png`; `workspace_shapes.json`: shapes fitted to
the workspaces (see "Shape approximations"). The `.ws` and `.json` files are installed in
`share/mc_robogami/workspaces` (`$MC_ROBOGAMI_WORKSPACE_DIR` overrides it).

`.ws` format (little endian): magic `RBGMWS\0\0`, `uint32` format (1), `uint32` header length, JSON header; then per
case the occupancy (1 bit per cell, C order), the convex hull's sample points (`float64`) and a display mesh (`float32`
vertices, `uint32` triangles). See `write_ws` in `scripts/robogami_workspace.py`.

## C++

```cpp
#include <mc_robogami/workspace.h>
auto ws = mc_robogami::Workspace::forModules({"big", "medium", "small"});      // B-M-S.ws, throws if missing
// or Workspace::forArm("B-M-S-yaw60"): a named arm, e.g. with turned connections (ws->yaw(): deg per connection)
Eigen::Vector3d g = X_0_base.rotation() * Eigen::Vector3d(0, 0, -1);            // world gravity in the base frame
const auto & c = ws->caseForGravity(g);
ws->contains(c, p);              // p in the arm base frame
ws->distanceToBoundary(c, p);    // m, negative inside, cell resolution
ws->lowestPoint(c, -g);          // lowest sampled end-effector position
mc_robogami::addWorkspaceToGui(*gui(), {"Workspace"}, ws, c.name, [&]() { return X_0_base; });
```

`stallFraction()` and `payloadMass()` give the torque settings the data was made with; compare them with the
controller's own torque limit.

## Python

```python
from robogami_workspace import Workspace  # workspace/scripts
ws = Workspace.load("workspace/data/B-M-S.npz")
c = ws.case_for_gravity(g)            # g: gravity in the arm base frame
ws.occupancy(c)                       # bool grid; cell ijk at ws.origin + ijk * ws.voxel
ws.cell_centres(c)                    # (n, 3), arm base frame
ws.contains(p, case=c)                # p in the arm base frame
ws.distance_to_boundary(p, case=c)    # m, negative inside
```

## Regenerating

After a change of `robogami.h` limits, the URDFs, `workspaces.yaml` or the sampling, regenerate (about 10 min for all
arms; numpy, scipy, matplotlib, pyyaml) and rebuild. `test_workspace` fails while the data doesn't match
`robogami.h`; `check` also compares the URDF hashes and settings:

```
export ROBOGAMI_URDF_DIR=<robogami_description install>/share/robogami_description/urdf
python3 workspace/scripts/robogami_workspace.py build [--arms B-M-S]
python3 workspace/scripts/robogami_workspace.py check
```

## Shape approximations

```bash
python3 workspace/scripts/fit_shapes.py --plot     # B, B-M, B-M-S, B-M-S-yaw60, geometric; --arms ... --case ...
python3 workspace/scripts/fit_shapes.py --reuse --html   # interactive 3D views of the saved fits
```

Fits simple shapes about the arm base's z axis to the workspace cells (largest intersection over union, IoU), and
writes the parameters to `data/workspace_shapes.json` (installed with the workspaces: controllers read it from
`Workspace::directory()`), cross-sections to `results/<arm>_<case>_shape.png` and, with `--html`, a standalone 3D
view to `results/<arm>_<case>_shapes.html` (any browser, offline: toggle shapes, opacity,
section cut). For an arm with connection yaws the view also shows the same modules without them (B-M-S in
`B-M-S-yaw60`'s, magenta, own opacity slider); `--compare ARM ...` picks other arms. Each shape also has a
three-lobed version: the radius varies as `a (1 + e cos 3φ)`, following the
modules' three legs. Best fits (mm, base frame), geometric case (up to 3 modules it equals every torque case):

| arm   | simple shape                           | IoU  | three-lobed (e)          | IoU  |
|-------|----------------------------------------|------|--------------------------|------|
| B     | ellipsoid, z0 92, radius 22, c 36      | 0.71 | ellipsoid (0.18)         | 0.80 |
| B-M   | ellipsoid, z0 177, radius 102, c 76    | 0.76 | ellipsoid (0.16)         | 0.86 |
| B-M-S | half ellipsoid, base z0 152, radius 227, height 239 | 0.79 | half ellipsoid (0.09) | 0.86 |
| B-M-S-yaw60 | half ellipsoid, base z0 136, radius 233, height 255 | 0.88 | half ellipsoid (0.05) | 0.91 |

A two-part superellipsoid (separate height and exponent above and below the widest point) reaches 0.86 to 0.88
with lobes (0.93 for B-M-S-yaw60, rounder). Not captured: B-M-S's ring below the dome's base, at 170 to 240 mm from
the axis (B-M-S-yaw60 loses most of it).

## Limitations

- **Static torques:** no dynamics, no contact or interaction forces; the payload is 0 kg.
- **Sampling:** the grid under-estimates thin regions slightly; the boundary is at cell resolution (3–10 mm).
- **End-effector orientation:** C++ answers position queries only; the per-cell direction sets are in the `.npz`.
- **Collisions:** not checked: between modules and with the body the arm is mounted on. A separate check of the
  modules' convex hulls found no collisions between adjacent modules for B-M-S, B-M-S-yaw60 and B-M-S-yaw30-30, except a structural
  contact: the upper legs of the lower module touch the base plate of the upper one.
