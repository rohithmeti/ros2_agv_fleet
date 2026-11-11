# agv_fms core libraries: origin and changes

The four packages in this folder are **derived from Open-RMF** (https://github.com/open-rmf), Copyright (C) Open Source
Robotics Foundation, licensed under the **Apache License 2.0** (the full text is in each package's `LICENSE.md`).
Every source file keeps its original copyright and licence header.

| Here | Derived from | Upstream version | What it provides to agv_fms |
|---|---|---|---|
| `fms_utils`   | `rmf_utils`   | 1.8.0  | small C++ helpers (`impl_ptr`, `optional`, math) |
| `fms_traffic` | `rmf_traffic` | 3.8.0  | navigation graph, time-optimal route planner, trajectories, conflict detection, traffic schedule, negotiation, blockade (lane reservation); includes the bundled FCL 0.6 (BSD) in `thirdparty/` |
| `fms_battery` | `rmf_battery` | 0.5.0  | battery and power-consumption models used to predict the state of charge |
| `fms_task`    | `rmf_task`    | 2.10.0 | task model (delivery, loop/patrol, charge), robot state, cost estimate, task planner (allocation) |

Copied on 2026-11-11 from the source build in `~/ros2_fleet/src/rmf` (commit 9899543).

## Changes made in this copy (Apache-2.0 section 4(b))
1. **Renamed** packages, CMake targets, C++ namespaces, include directories and include guards:
   `rmf_utils -> fms_utils`, `rmf_traffic -> fms_traffic`, `rmf_battery -> fms_battery`, `rmf_task -> fms_task`
   (`RMF_* -> FMS_*` for macros). Behaviour unchanged by this step.
2. **Removed** the upstream unit tests (`test/`), changelogs and quality declarations, and the test sections of the
   CMakeLists (they need Open-RMF's catch2 helper package). The tests remain available upstream.
3. `package.xml`: new description and maintainer; the original authors are kept as `<author>`.

Later functional changes for the AGV use case are listed below as they are made.

## Functional changes
_(none yet)_
