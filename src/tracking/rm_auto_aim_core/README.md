# rm_auto_aim_core

Pure C++ algorithms behind the production auto-aim path. The package has three
test seams:

1. `PnpSolver::solve`: IPPE multi-solution selection, world transform, Yaw
   reprojection search, depth/reprojection rejection.
2. `TargetEstimator::{init,predict,update,armors}`: 11-state circular target
   model, plate handoff by geometry, NIS rejection, and tracking health.
3. `BallisticAimSolver::solve`: low-arc projectile solution, flight-time
   iteration, incoming/leaving armor selection, unsolvable-trajectory handling.
ROS adaptation is kept in `armor_tracker`; this package accepts ordinary C++
types and remains ROS-independent.

## State and measurement

The estimator state follows the Tongji circular model:

```text
cx, vx, cy, vy, cz, vz, yaw, yaw_rate, radius, radius_delta, z_delta
```

The four-dimensional measurement is world position plus armor Yaw. The armor
index is inferred geometrically; the classified robot number is not treated as
the physical plate index.

## Coordinate contract

- World/odom uses `+Z` up.
- A6 Pitch is world/horizontal Pitch: upward is negative.
- The ballistic solver returns the low arc.
- Mechanical DM limits remain on the MCU and are not applied here.

## Validation boundary

The tests are host and ROS 2 build tests. They validate algorithms and message
mapping, not camera calibration accuracy, TF timestamps, live tracking, serial
transport, or motion safety on the robot.

## Third-party notices

### TongjiSuperPower/sp_vision_25

The PnP Yaw reprojection search, circular multi-armor target model, and
low-arc ballistic flight-time iteration are adapted from:

- Project: `TongjiSuperPower/sp_vision_25`
- Source: <https://github.com/TongjiSuperPower/sp_vision_25>
- Reference commit: `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`
- Upstream files: `tasks/auto_aim/solver.cpp`,
  `tasks/auto_aim/target.cpp`, `tasks/auto_aim/aimer.cpp`,
  `tools/trajectory.cpp`

The implementation in this package was adapted for this repository's 11-state
interface, configurable armor dimensions, PnP quality diagnostics, ROS message
covariances, and A6 world-Pitch convention. It is not a direct copy of the
upstream task loop.

MIT License

Copyright (c) 2025 TongjiSuperPower

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
