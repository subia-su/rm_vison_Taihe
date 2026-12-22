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
