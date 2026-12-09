# Status: the `localization-fix` branch

Where the car work on this branch stands, so the next agent can carry on. Last updated 2026-12-09.
Trust git, the YAML and the bags over this file; update it when you change what it says.

## What the branch has (and `main` doesn't)

- **Localization:** `ackermann_ekf` is the odom source (`/hal/ekf_odom`, owns `odom -> base_link`);
  the particle filter reads `/hal/filter_scan` and has a braking gate (`localize.yaml`
  `braking_gate_*`: `skip` mode, from 6.0 m/s). The YAML comments hold the history of every value.
- **Stanley** at 10 m/s, `k_h` 1.05, `k_e` 1.0, `speed_lookahead_s` 0.4; follows `/local_planner/path`
  while `/local_planner/active` is true (`2eb1dc2`). Reference setups to revert to:
  `src/action/stanley_controller/README.md`, "Reference setups".
- **Frenet local planner** (`LOCAL_PLANNER=frenet`, teammates' work) and the costmap.
- **Tracks:** `e7_fifth_v3` with real corner widths, and friction variants `-mu035` to `-mu050`.
- **Limiter:** `vesc.yaml` `grip_accel_limit` 4.5 (5.0 was tried once and undone, `9b5145d`).
- **RealSense vslam mode:** zstd level 1 on infra1/2 (`b032e2b`), so both record at 60 Hz.
- `main` was merged in on 2026-12-09 (`134369f`). No PR yet.

## Car results (E7 fifth floor, CCW, bags in `bags/` on the car)

| Bag | Track | Setup | Result |
| --- | --- | --- | --- |
| `recording_20261130_210652` | mu 0.475 | gate 4.0, `k_h` 0.95, `k_e` 0.7 | clean lap; CTE median 0.16 / p95 0.50 / max 0.91 m |
| `recording_20261201_191028` | mu 0.475 | same | ran 1.4-1.6 m wide at the last corner into the wall (see below) |
| `recording_20261201_194712` | mu 0.475 | gate 6.0, `k_h` 1.05, `k_e` 1.0 | clean lap 24.10 s (standing start), peak 9.79 m/s; CTE 0.12 / 0.34 / 0.49 m, no weave |
| `recording_20261201_195103` | mu 0.50 | same | clean lap 24.26 s, peak 8.85 m/s; CTE 0.12 / 0.51 / 0.69 m |
| `recording_20261201_195817` | mu 0.50 | + grip 5.0 | 0.84 m wide at the last corner, brushed the wall (a bag lay on the track); then a power cut, bag never closed |

The raceline plans 18.5-18.8 s a lap; every lap so far is a single standing-start lap. A flying lap
is still missing. Apex speeds match the plan, and no sliding has been seen up to mu 0.50.

## Open problems

**1. The last corner (s 100-108 m, just before the start/finish).** Braking into it from 5.6-5.8 m/s:
- gate from 4.0 m/s: scans are skipped through turn-in, and when they resume the pose jumps 0.5-1 m
  along the track and 9-12 deg (191028: hit the wall);
- gate from 6.0 m/s: scans stay in use, and the localization heading swings 9-15 deg against the gyro
  at s 100-103; Stanley (`k_h` 1.05) steers after it, then needs 20-30 deg back (all three Dec 1 laps).
Neither is solved. `forward_mask` was tried before and flipped the pose (`localize.yaml` comments).

**2. Speed: about 6 s a lap slower than the car's own raceline.** `speed_chain.py` on 194712 and
195103 (an estimate; about 2 s is the standing start):

| Cause | Time per lap |
| --- | --- |
| Stanley commands below the raceline: `speed_lookahead_s` 0.4 takes the slowest point 0.4 s ahead, so it brakes ~3 m early | 2.3-2.4 s |
| Limiter corner derating: estimates lateral accel from the commanded steering (v^2 tan(δ)/L), 2.5x the measured v * yaw rate, so exits sit on the 0.5 m/s^2 `min_corner_accel` floor | 1.1-1.2 s |
| Plain `max_accel` 3.3 while behind the plan (the raceline also assumes 3.3) | 1.1 s |
| Launch rules (`launch_blend_speed` 1.5, `high_steer_launch_accel` 1.5): also fire at the hairpin exit (apex 1.1-1.3 m/s) | 0.9 s |
| Motor lag 0.4 s; VESC taper from 8.66 m/s (`l_max_erpm` 50000) | ~0.03 s today |

Hypotheses, in order: (H1) `speed_lookahead_s` 0.4 -> 0.25 -> 0.15; (H2) `min_corner_accel`
0.5 -> 1.5-2.0, or compute the derating from the measured yaw rate (code, `vesc_ackermann`
`speed_limiter.cpp`); (H3) apply the launch rules only from a standstill; (H4) `max_accel` 4.0 with
a raceline regenerated for it (watch for wheelspin); (H5) VESC `l_max_erpm` 70000 once the
straights get faster; (H6) a higher-mu raceline last. One change per drive, analysed before the next.

**3. Stanley straightens the wheels when the dead man is released** (`dead_stop()` sends speed 0 and
steering 0 while the car still rolls at up to 4 m/s^2 of braking). Released mid-corner, the car goes
straight on. Proposed: keep steering along the path until stopped. Not changed.

**4. Stanley + Frenet never run together on the car.** The Stanley side is unit-tested against a fake
planner only. Watch: the car's `frenet_planner.yaml` caps `max_velocity_mps` at 3.0 (a big step from
the 10 m/s raceline at every hand-over); sim Stanley runs at 20 Hz against Frenet's 0.06 s
`steering_command_timeout_s`; sim and car Stanley gains differ.

**5. Power.** Two identical 3S packs since 2026-12-01: one for the VESC, one for the Jetson, lidar and
camera. Only the drive pack is measured (`/hal/battery`, black box); the Jetson pack cut out twice on
2026-12-01, after about an hour on (about 25-27 Wh of electronics, as in November). The INA226 path
(`JETSON_BATTERY=true`) has no hardware yet. Swap or charge the Jetson pack before builds and long
recordings. The raceline car profile still says `mass_kg: 3.74`; the car is heavier now.

## cuVSLAM recordings (`REALSENSE_MODE=vslam`, preset `car_vslam`)

At zstd level 3 the camera node could not compress both infrared images at 60 Hz (40 Hz, one pair in
three dropped); level 1 fixed it. 2026-12-03 bags, all closed: `double_loop_test` (3.9 GB, 59.0 Hz),
`recording_20261203_202422` (2.4 GB, 59.8 Hz), `multi_loop_closure` (8.1 GB, 59.5 Hz) and the 25 s
test `vslam_zstd1_test_20261203`. About 1.1 GB per minute of recording.

## Car state (last checked 2026-12-04)

- Checkout `~/muhtasim_wato_f1tenth` at `b032e2b`: run `git pull` for the merge.
- `watod-config.local.sh` holds the Stanley setup (`interfacing world_modeling action:dev`,
  `CONTROLLER=stanley`, `TRACK=e7_fifth_v3-mu050`, `CLAUDE_CODE=false`); the vslam version is
  saved as `~/watod-config.local.sh.vslam_20261203`.
- The `infrastructure:local` image was rebuilt from another checkout (`cuVSLAM` branch). Rebuild
  ours before the next run. The action dev container is gone: after `./watod up`, build in it with
  `colcon build --packages-up-to stanley_controller frenet_planner pure_pursuit race_tracks mppi_cpp action_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release`
  (`action_bringup` needs `mppi_cpp` installed).

## Car gotchas found in this work

- All checkouts on the car share the `:local` image tags. Before `./watod up`, check which
  checkout built them: `docker inspect -f '{{index .Config.Labels "org.watonomous.mono_dir"}}' <image>`.
- Bags are written by root: deleting one needs `sudo rm -rf`; renaming its folder works without it.
- The car's host Python has no `mcap`: use `agents/scripts/bags/` (plain Python + numpy), piped over
  SSH. They also read bags left open by a power cut.
- Unplugging a mounted USB stick leaves a broken `/mnt/usb` (`sudo umount -l /mnt/usb`); the stick
  then comes back under another device name. The DataTraveler stick used so far writes at about 7 MB/s.

## Before this branch goes to `main`

- Remove `just-execute` (`.claude/skills/just-execute`, `agents/workflows/just-execute.md`, its
  `AGENTS.md` and `CLAUDE.md` lines): the branch owner asked for it.
- Decide whether the friction tracks go in; drop `config/car/stanley_controller.yaml.old` and `.old2`.
- Run `./watod test action action_bringup` and `./watod test interfacing` after the merge.
