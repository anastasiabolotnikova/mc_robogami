Robogami robot module
================

This package contains the robot module for the Robogami robot.

It is an essential software component to use Robogami with [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) control framework.

## Requirements

[mc_rtc](https://jrl-umi3218.github.io/mc_rtc/)

[robogami_description](https://github.com/anastasiabolotnikova/robogami_description)

## Clone

```
git clone https://github.com/anastasiabolotnikova/mc_robogami
```

## Build-install

Install into mc_rtc's prefix (the robot module goes to mc_rtc's `lib/mc_robots` in any case); `sudo` only if that
prefix is not yours:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_INSTALL_PREFIX=<mc_rtc install prefix>
cmake --build build --target install
```

## Use
Once installed, the robot module can be used in an mc_rtc controller. Controllers that use the headers below find
them as a CMake package:

```cmake
find_package(mc_robogami REQUIRED)
target_link_libraries(MyController PUBLIC mc_rtc::mc_control_fsm mc_robogami::mc_robogami)
```

Refer to [robogami_controller](https://github.com/anastasiabolotnikova/robogami_controller) for a
single-module example.
How the default stance and the max distance limits are computed from the URDF is described in
[src/README.md](src/README.md).

## Named postures

`src/robogami_postures.h` (installed as `<mc_robogami/robogami_postures.h>`, header only) gives each module size five
postures with all three motors at the same angle, as full joint vectors (motors and the passive joints of the closed
leg chains, and the top hinges of legs 2 and 3, `l2TopMove`/`l3TopMove`, which hinge like leg 1's `l1topBase`):

| Posture | Rule |
|---|---|
| `compact` | smallest motor angle of the valid motor range: the most compact the controller allows (inside the dampers' slow-down zone) |
| `mid-compact` | smallest motor angle at which no joint is within 10 % of its range from a limit and no leg-corner or plate distance is within its interaction distance (outside every damper's slow-down zone) |
| `stretched` | largest such motor angle |
| `middle` | top plate halfway in height between `mid-compact` and `stretched` |
| `mid-stretched` | top plate halfway in height between `middle` and `stretched` |

| Module | compact | mid-compact | middle | mid-stretched | stretched | valid motor range (1 % joint margin) |
|---|---|---|---|---|---|---|
| big, medium | 0.014 rad, top plate 41.0 mm | 0.170 rad, 53.0 mm | 0.546 rad, 87.0 mm | 0.752 rad, 104.0 mm | 1.012 rad, 121.0 mm | 0.014-1.386 rad |
| small | 0.014 rad, 48.3 mm | 0.140 rad, 57.0 mm | 0.519 rad, 87.2 mm | 0.717 rad, 102.3 mm | 0.960 rad, 117.3 mm | 0.014-1.345 rad |

Limits that set them: mid-compact, the leg-corner self-collision distance (big, medium) or the motor margin (small);
stretched, the waterbomb-hinge overstretch distance (all sizes).

```cpp
#include <mc_robogami/robogami_postures.h>
const auto & p = mc_robogami::posture(robot.module().name, "stretched");
postureTask->target(p.joints);   // or p.motorAngle for the three motors only
```

The values are computed by `scripts/compute_postures.py` with the closed-chain model of one module in
`Reconfiguration_SRL/extension` (checked against a controller sweep); the script also recomputes the default stance
and matches `robogami.in.cpp`. Rerun it after a change of `robogami_description` or of the constants in `robogami.h`:

```
python3 scripts/compute_postures.py --extension <Reconfiguration_SRL>/extension --urdf-dir <robogami_description>/urdf
```

## Arm workspaces

`<mc_robogami/workspace.h>` (header only) gives controllers the precomputed workspaces of arms of several modules:
the end-effector positions reachable within the modules' limits and, per mount (gravity direction in the arm base
frame), within 30 % of the motors' stall torque. Arms shipped: B, B-M, B-M-S, B-M-M-S, B-M-S-yaw60 (the medium
module turned 60° on the big one: 11 % more volume, `Workspace::forArm("B-M-S-yaw60")`) and B-M-S-yaw30-30 (medium
turned 30° on big, small 30° on medium: 9 % more volume).

```cpp
#include <mc_robogami/workspace.h>
auto ws = mc_robogami::Workspace::forModules({"big", "medium", "small"});
const auto & c = ws->caseForGravity(gravityInArmBase);   // or ws->geometric()
ws->contains(c, p); ws->distanceToBoundary(c, p); ws->lowestPoint(c, up);
mc_robogami::addWorkspaceToGui(*gui(), {"Workspace"}, ws, c.name, armBasePose);
```

Method, cases, regeneration and limitations: [workspace/README.md](workspace/README.md).
