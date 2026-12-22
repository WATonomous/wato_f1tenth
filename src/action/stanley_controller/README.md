# stanley_controller

Stanley path-tracking controller. Follows `/global_planner/path` using the heading and cross-track
error at the front axle; speed comes from the path. Select it with `CONTROLLER=stanley` and
`LOCAL_PLANNER=none`.

## Control law

Each tick (`control_rate_hz`):

1. Find the waypoint closest to the front axle (`wheelbase` ahead of the pose), searching
   `closest_point_window` waypoints ahead of the last one. Beyond `closest_point_recovery_dist`,
   search the whole path.
2. Heading error `ψ`: path heading (closest → next waypoint) minus yaw.
3. Cross-track error `e`: distance from the front axle to the path segment it is on, positive when
   the car is right of the path.
4. Steering, clamped to ±`max_steering_angle`, with `v` the speed from `/hal/odom`:

   ```text
   δ = g·k_h · ψ + atan2(g·k_e · e, |v| + k_soft)       g = clamp(gain_schedule_speed_mps / |v|, gain_schedule_min, 1)
       + k_ff · κ_ahead · (wheelbase + understeer · v²)     feedforward (0 in sim)
       + k_yaw · (v · κ − r)                                yaw-rate damping (0 in sim)
   |δ| ≤ max_lateral_accel_mps2 · (wheelbase / v² + understeer)   grip cap (0 = off, in sim)
   ```

   `κ` is the path's curvature at the closest point and `κ_ahead` the curvature `|v| · ff_lookahead_s`
   ahead. `r` is the measured yaw rate from `yaw_rate_topic`; without a fresh one (0.1 s) there is no
   damping. The feedforward turns in on time instead of waiting for an error; the damping stops the
   weave that spun the car at 8.7 and 7.7 m/s on 2026-12-18.

5. Speed: the slowest waypoint `z` (raceline speed) within `|v| · speed_lookahead_s` metres ahead,
   so the car brakes before slow corners, capped at `speed_limit`.

With the dead man switch released, no path, or no pose for `pose_timeout_s`, it publishes a zero
command. If the pose goes stale while armed, the car stays stopped after localization comes back
until the dead man switch is released and pressed again.

## Topics

| | Topic | Type |
| --- | --- | --- |
| in | `/global_planner/path` (latched) | `nav_msgs/Path` |
| in | `/hal/localization/odom` (pose) | `nav_msgs/Odometry` |
| in | `/hal/odom` (speed) | `nav_msgs/Odometry` |
| in | `/hal/dead_man_switch` | `std_msgs/Bool` |
| in | `/local_planner/path` (`LOCAL_PLANNER` set) | `nav_msgs/Path`, base_link, open, speed in `z` |
| in | `/local_planner/active` (latched, `LOCAL_PLANNER` set) | `std_msgs/Bool` |
| out | `/hal/drive/autonomy` | `ackermann_msgs/AckermannDriveStamped` |
| out | `/debug/stanley/markers` | `visualization_msgs/MarkerArray` |
| out | `/debug/stanley/path` (latched, once per path) | `visualization_msgs/MarkerArray` |
| out | `/debug/stanley/{cte, heading_error, heading_term, cte_term, delta_cmd}` | `std_msgs/Float32` |

The debug topics are published only when `enable_debug_vis` is true, at up to `debug_vis_rate_hz`.

With `LOCAL_PLANNER` set (for example `frenet`), the launch file sets `use_local_planner`. Stanley then
follows `/local_planner/path` while `/local_planner/active` is true and the path is younger than
`local_path_timeout_s`, and the global path otherwise. The local path is transformed into the map
frame at its own timestamp (the latest transform if that time isn't buffered), read as an open path
(no wrap from its end to its start, and no speed look-ahead past its end), and searched whole every
tick. It logs `following the local path` / `following the global path` when it switches, and the
debug markers and text show which path it is following.

## Parameters

In `action_bringup/config/{car,sim}/stanley_controller.yaml`:

| Parameter | Car | Sim | |
| --- | --- | --- | --- |
| `speed_limit_active` | true | true | apply `speed_limit` |
| `speed_limit` | 10.0 | 5.0 | m/s |
| `speed_lookahead_s` | 0.25 | 0.0 | s of driving to look ahead for the speed (0 = closest waypoint) |
| `k_h` | 0.80 | 0.75 | heading gain |
| `k_e` | 0.85 | 0.2 | cross-track gain |
| `k_soft` | 0.5 | 0.5 | low-speed softener, m/s |
| `k_ff` | 0.30 | 0.0 | curvature feedforward weight |
| `understeer_rad_per_mps2` | 0.035 | 0.0 | rad lost per m/s² of sideways accel (0.05 measured 2026-12-18; 0.035 drove better) |
| `ff_lookahead_s` | 0.12 | 0.0 | s: the steering lag |
| `k_yaw` | 0.0 | 0.0 | rad of steering per rad/s of extra yaw rate |
| `gain_schedule_speed_mps` | 4.0 | 0.0 | m/s: `k_h` and `k_e` fall as 1/v above this (0 = off) |
| `gain_schedule_min` | 0.35 | 0.35 | the smallest factor on `k_h` and `k_e` |
| `max_lateral_accel_mps2` | 4.5 | 0.0 | m/s²: grip cap on the steering at speed (0 = off) |
| `yaw_rate_topic` | `/hal/ekf_odom` | `""` | Odometry with the yaw rate in `twist.angular.z` (`""` = no damping) |
| `max_steering_angle` | 0.35 | 0.52 | rad |
| `wheelbase` | 0.324 | 0.324 | m |
| `closest_point_window` | 40 | 40 | waypoints |
| `closest_point_recovery_dist` | 2.0 | 2.0 | m |
| `pose_timeout_s` | 0.5 | 0.5 | s, stop without a fresh pose |
| `use_local_planner` | launch | launch | set from `LOCAL_PLANNER` by the launch file |
| `local_path_timeout_s` | 0.5 | 0.5 | s: an older local path falls back to the global path |
| `control_rate_hz` | 50 | 20 | Hz |
| `enable_debug_vis` | true | true | |
| `debug_vis_rate_hz` | 20 | 20 | Hz |

`speed_limit`, `speed_lookahead_s`, `k_h`, `k_e` and `control_rate_hz` have no default in code, so
the node won't start if one is missing from the YAML. `control_rate_hz`, `debug_vis_rate_hz`,
`closest_point_window`, `closest_point_recovery_dist` and `pose_timeout_s` must be greater than 0;
`speed_lookahead_s` must be 0 or more.

## Running

```bash
export CONTROLLER="stanley"     # watod-config.local.sh
export LOCAL_PLANNER="none"
./watod build && ./watod up
```

Arm inside a container or with the gamepad dead man button (R1) in car:

```bash
ros2 topic pub --qos-durability transient_local --once /hal/dead_man_switch std_msgs/msg/Bool "{data: true}"
```

To tune on the car without rebuilding images, run `action` as a dev container and relaunch after
each YAML change:

```bash
export ACTIVE_MODULES="interfacing world_modeling action:dev"   # watod-config.local.sh
./watod up && ./watod -t action_bringup_dev
colcon build --packages-select action_bringup stanley_controller && source install/setup.bash
ros2 launch action_bringup action.launch.yaml
```

The dev container doesn't start the controller itself; launch it again after a reboot.

## Tests

The control law is in `src/stanley.cpp` (no ROS node), with unit tests in `test/test_stanley.cpp`:

```bash
./watod test action stanley_controller                                    # on the host
colcon build --packages-up-to stanley_controller wato_test && colcon test --packages-select stanley_controller   # in the dev container
```

## Debug markers

| Marker | Meaning |
| --- | --- |
| grey line | path (on `/debug/stanley/path`) |
| yellow sphere | front axle |
| green sphere | closest waypoint |
| green arrow | path heading |
| orange arrow | car heading |
| CTE line | cyan/blue: right of path, yellow/red: left; greener = smaller |
| magenta arrow | steering command |

## Tuning

`k_h`, `k_e`, `k_ff`, `k_yaw`, `understeer_rad_per_mps2`, `ff_lookahead_s`, `gain_schedule_speed_mps`,
`gain_schedule_min`, `max_lateral_accel_mps2` and `speed_limit` can change
while it runs: `ros2 param set /stanley_controller_node k_yaw 0.15`.

| Symptom | Change |
| --- | --- |
| Turns in late, runs wide | raise `k_h` or lower `speed_limit` |
| Enters slow corners too fast | raise `speed_lookahead_s` |
| Weaves on straights, or the rear steps out at speed | lower `gain_schedule_speed_mps` (3.5) |
| Runs wide in fast bends | raise `gain_schedule_speed_mps` (4.5); if the log shows steer at its cap, raise `max_lateral_accel_mps2` |
| Spins or snaps sideways when the pose jumps at speed | lower `max_lateral_accel_mps2` (4.0) |
| Turns in too early or cuts corners | lower `k_ff` |
| Sluggish turn-in with `k_yaw` set | lower `k_yaw` |
| Stays off the line | raise `k_e` |
| Twitchy at low speed | raise `k_soft` towards 1.0 |
| Closest point jumps across the track | lower `closest_point_window` |

| `control_rate_hz` | `k_h` | `k_e` | `speed_limit` | `speed_lookahead_s` |
| --- | --- | --- | --- | --- |
| 20 | 0.85 | 0.7 | 4.0 | 0 |
| 50 | 1.3 | 0.9 | 4.5 | 0 |
| 50 | 1.0 | 0.9 | 6.0 | 0.4 |
| 50 | 0.95 | 0.85 | 10.0 | 0.4 |
| 50 | 0.95 | 0.7 | 5.0 | 0.4 |
| 50 | 0.95 | 0.7 | 10.0 | 0.4 |
| 50 | 1.05 | 1.0 | 10.0 | 0.4 |
| 50 | 0.85 | 0.85 | 10.0 | 0.4 |
| 50 | 0.70 | 0.67 | 10.0 | 0.4 |
| 50 | 0.70 | 0.67 | 10.0 | 0.25 |

All rows but the last three were driven with the old servo gain (-0.5635 in `vesc.yaml`), where the wheels turned 0.67 of
the angle asked for: multiply their `k_h` and `k_e` by 0.67 to compare. The last three (2026-12-13) have the corrected
gain (-0.84): 0.85 / 0.85 swung lock to lock under braking from 9 m/s and hit the side; 0.70 / 0.67 is the old
1.05 / 1.0 converted, and was stable braking from 9.7 m/s; the last row brakes later: fastest so far, but wide in the last corner.

At 9 m/s the car brakes hard into the e7 bottom-hallway corner, the nose dives, the lidar reads the
floor 3-4 m ahead and the particle filter falls 1.7-2.9 m behind, so Stanley turns in late and hits
the wall (2026-11-10 and 11). The car was capped at 5 m/s for a day; it is back at 10 to test the EKF
and particle filter fixes (`localization-fix`). If those don't hold, cap it at 5 again, or as a last
resort brake more gently (`max_decel` 2.5 in `vesc.yaml`, with a raceline planned for it).

### Reference setups

**Current setup** (PSE fifth floor, 2026-12-21): set S10, `k_h` 0.80, `k_e` 0.85, `k_ff` 0.30, understeer 0.035,
`k_yaw` 0, with the speed schedule and grip cap. Clean clockwise from 6.5 to 10 m/s, 30.0 s laps at 10. Driven clockwise
only; counter-clockwise the best set was S4 (`k_h` 0.70, `k_e` 0.85, `k_ff` 0.20, understeer 0.05, `k_yaw` 0.05: 29.7-29.9 s).

**E7 fifth floor, CCW** (servo gain -0.84, commit `220c327`, 2026-12-15): `k_h` 0.70, `k_e` 0.67, `speed_limit` 10.0,
`speed_lookahead_s` 0.25, particle filter `laser_yaw_offset_deg` 1.5, `TRACK=e7_fifth_v3-mu0475` (20.95 s laps) or
`e7_fifth_v3-mu0475-hairpin` (20.60 s lap). No hits; line offset above 7 m/s 0.07 m.

Older values to go back to, all with the old servo gain: restore `vesc.yaml` and `config/car/stanley_controller.yaml`
together, never one alone. Restore a file with `git checkout <commit> -- <file>`; `TRACK` is set in the car's
`watod-config.local.sh`.

| | mu 0.475 reference | mu 0.50 reference (track since removed) |
| --- | --- | --- |
| `TRACK` | `e7_fifth_v3-mu0475` | `e7_fifth_v3-mu050` (in the git history) |
| Stanley `k_h` / `k_e` / `speed_limit` / `speed_lookahead_s` | 1.05 / 1.0 / 10.0 / 0.4 | same |
| `braking_gate_min_speed` (`localize.yaml`) | 6.0 | same |
| `grip_accel_limit` / `min_corner_accel` / `max_accel` / `max_decel` (`vesc.yaml`) | 4.5 / 0.5 / 3.3 / 4.0 | same |
| Commit | `7ebcff4` | `7ebcff4` |
| Result | clean lap 24.10 s, peak 9.79 m/s, CTE p95 0.34 m (bag 20261201_194712) | lap 24.26 s, peak 8.85 m/s, CTE p95 0.51 m, but it hit the wall at the last corner (bag 20261201_195103) |

Tried on mu 0.50 and undone: `grip_accel_limit` 5.0 (2026-12-01, bag 20261201_195817). One run, 0.84 m wide at the
last corner and a brush with the wall, with a bag lying on the track there, so it says little about 5.0.

Open problem on all three laps above: braking into the last corner (5.8 -> 3 m/s, scan in use since the gate starts
at 6 m/s) the localization heading swings 9-15 deg against the gyro at s 100-103 m, Stanley steers after it, then
needs 20-30 deg the other way.
