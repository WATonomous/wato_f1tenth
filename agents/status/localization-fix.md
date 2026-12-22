# Status: the `localization-fix` branch

Where the car work on this branch stands, so the next agent can carry on. Last updated 2026-12-21.
Trust git, the YAML and the bags over this file; update it when you change what it says.

## What the branch has (and `main` doesn't)

- **Localization:** `ackermann_ekf` is the odom source (`/hal/ekf_odom`, owns `odom -> base_link`);
  the particle filter reads `/hal/filter_scan` and has a braking gate (`localize.yaml`
  `braking_gate_*`: `skip` mode, from 6.0 m/s). The YAML comments hold the history of every value.
- **Stanley** at 10 m/s, `k_h` 0.80, `k_e` 0.85, `k_ff` 0.30 (S10, 2026-12-21; 0.70 / 0.67 before), `speed_lookahead_s` 0.25 (0.4 until 2026-12-13); follows `/local_planner/path`
  while `/local_planner/active` is true (`2eb1dc2`). Reference setups to revert to:
  `src/action/stanley_controller/README.md`, "Reference setups".
- **Frenet local planner** (`LOCAL_PLANNER=frenet`, teammates' work) and the costmap.
- **Tracks:** `e7_fifth_v3` with real corner widths, `-mu0475` and `-mu0475-hairpin` (the car's). The other friction
  variants (`-mu035` to `-mu050`, `-fixed`, `-refined-mu044`) were removed before the merge; they are in the history.
- **Limiter** loosened 2026-12-13, not driven yet: `launch_blend_speed` 0.8, `grip_accel_limit` 5.2, `min_corner_accel` 2.0
  (were 1.5 / 4.5 / 0.5).
- **Steering calibration** 2026-12-13: servo gain -0.5635 -> -0.84, full lock 0.35 rad. Manual lap (bag
  `20261213_201054`): got/asked 1.03 below 1.5 m/s, 0.98 at 2 m/s, 0.75 at 3 m/s (tyre slip). Not driven by Stanley yet.
- **Particle filter** `z_short` 0.02 -> 0.005 (`a9bad71`): the old value preferred poses with more free space ahead, so
  the pose slid back along the hallway while parked and flipped 180 deg (same bag, t 34-41 s; the braking gate was off).
  Found by replaying the filter offline on 4 laps. It does not fix the last-corner swing (up to 26 deg on `195103`).
- **RealSense vslam mode:** zstd level 1 on infra1/2 (`b032e2b`), so both record at 60 Hz.
- **Stanley, 2026-12-18:** speed schedule for `k_h`/`k_e` (1/v above 4 m/s, down to 0.35; fixed the 8-10 m/s weave),
  grip cap `max_lateral_accel_mps2` 4.5 (`274f866`), curvature feedforward and yaw damping in the code but off on
  the car (no better; `k_yaw` 0.2 made the weave worse). All live-tunable (`ros2 param set`).
- **Particle filter, 2026-12-18 (`0798d77`), not driven yet:** `update_on_new_scan_only: true` (each scan was
  scored 1-2 times: odometry 100 Hz, scans 40 Hz) and `motion_dispersion_theta` 0.25 -> 0.05. See "PSE fifth floor".
- **Track `pse_fifth_floor_variation_1`** (PSE fifth floor slam map, 111 m CCW), raceline solved with the car's
  measured steering (`steer_model` in the generator's `refine_raceline.py`).
- `main` was merged in on 2026-12-09 (`134369f`). No PR yet.

## Car results (E7 fifth floor, CCW, bags in `bags/` on the car)

| Bag | Track | Setup | Result |
| --- | --- | --- | --- |
| `recording_20261130_210652` | mu 0.475 | gate 4.0, `k_h` 0.95, `k_e` 0.7 | clean lap; CTE median 0.16 / p95 0.50 / max 0.91 m |
| `recording_20261201_191028` | mu 0.475 | same | ran 1.4-1.6 m wide at the last corner into the wall (see below) |
| `recording_20261201_194712` | mu 0.475 | gate 6.0, `k_h` 1.05, `k_e` 1.0 | clean lap 24.10 s (standing start), peak 9.79 m/s; CTE 0.12 / 0.34 / 0.49 m, no weave |
| `recording_20261201_195103` | mu 0.50 | same | lap 24.26 s, peak 8.85 m/s; CTE 0.12 / 0.51 / 0.69 m. **Not clean:** hit the wall at the last corner (t 20.3 s, 61 m/s^2 on the IMU, same spot as 195817) |
| `recording_20261201_195817` | mu 0.50 | + grip 5.0 | 0.84 m wide at the last corner, brushed the wall (a bag lay on the track); then a power cut, bag never closed |

The raceline plans 18.5-18.8 s a lap; every lap so far is a single standing-start lap. A flying lap
is still missing. Apex speeds match the plan; mu 0.475 is the fastest line driven without a hit.

**Bags for modelling the car** (scanned 2026-12-13; the 1 December bags have both packs in, 3.822 kg,
the earlier ones one pack, 3.455 kg):

| Want | Bag |
| --- | --- |
| Clean laps | `20261121_194250` (35 s of autonomy, the longest), `20261130_210652`, `20261201_194712` |
| Full stop from ~9 m/s | `20261113_215308` (9.6 -> 0), `20261121_192403` (t 62 s, 9.0 -> 0.2) |
| Pose flips ~200 deg under braking, with a hit | `20261121_193033` (t 34.5 s), `20261121_201454` (t 9.8 s) |
| Hits at the last corner | `20261113_215802` (t 34 s), `20261201_191028`, `_195103`, `_195817` |
| Raw scans with intensities, dim floor returns 4-5 m ahead | `20261121_192403`, `20261130_210652` |

19 bags from 10-13 November were deleted on 2026-11-21 to free space, with no copy: `20261111_184623`,
`_190159`, `20261112_191244`, `20261113_204858`, `_210025`, `_211155` and the crash laps of 11 November
among them. YAML comments still cite them.

`20261213_204641` (folder ends in `_FISHTAIL_hit`; mu 0.475, loosened limiter, new servo gain, `z_short` 0.005, `k_h`/`k_e` 0.85): fastest so far, 22.79 s
standing start (24.24 on 30 November from the same point), 21.98 s flying, 4.0 s off the raceline (was 5.9), accel while
turning 2.45 m/s^2 (was 1.0). Not clean: the steering oscillated lock to lock braking into corners A and C, 45 m/s^2 hit at s 86.

`20261213_205234` (`k_h` 0.70, `k_e` 0.67, rest the same): stable. Braking from 9.7 m/s into corner A peaked at 0.61 rad/s
yaw and 0.06 rad steer (3.51 and 0.35 with 0.85 / 0.85); no impact (max 18 m/s^2). Two pieces, not a full lap: s 107 -> 70
(someone in the way on the back straight), then s 80 -> 108 from standstill.

`20261213_210059` (same settings): **clean full lap**, one lap only. 22.95 s standing start (22.79 with the unstable gains,
24.24 on 30 November). Braked from 9.75 m/s into corner C with under 0.5 rad/s yaw; no impact (max 17 m/s^2); CTE
0.21 / 0.56 / 0.78 m. 4.0 s off the raceline, 2.5 s of it braking early. The wheel follows the command 0.12 s late under braking.

`20261213_210623` (`speed_lookahead_s` 0.25): **fastest so far, no impact**: 21.27 s flying, 21.99 s standing, 1.1 laps. Braking
early now costs 1.4 s. The last corner is the limit: it arrived at 6.8 m/s (5.7-6.4 before) and ran about 0.6 m wide to the
right (0.15 m before), lidar 0.35 m from the wall. Don't go below 0.25 until that corner is fixed. The scan fits the map
poorly around the start line (0.3-0.6, elsewhere above 0.9), so the pose is up to 0.8 m off along the track there.

**`20261213_214138` (folder ends in `_BRAKING_CRASH`): hit the wall at the first corner, 30 m into the first run on `-refined-mu044`. Cause: the braking gate.**
It was on from t 30.21 to 31.55 s (9.8 -> 4.5 m/s); with no scan the pose drifted 0.45 m sideways (the car was 0.5 m right of
the line and thought 0.05) and the car hit at 31.58 s. Not the raceline: the gate is the same on every track. Replayed on 6 laps
(`z_short` 0.005): gate off loses the pose on most laps. Using only the side beams while braking (beyond +-45 deg, heading noise
0.01 rad) never lost it in 36 runs and cut the worst sideways error on this lap from 0.35 to 0.23 m. Beyond +-60 deg lost 1 of 36.

**Lidar angle (2026-12-14).** The sim team found the lidar points ~1.5 deg left of where the car drives (`car-visit.md`,
section 5). Checked on 11 laps (scan-matched heading vs direction of travel on straights): +1.4 to +1.7 deg on the
December laps, +0.7 to +1.2 in November (the mount moved in late November). Uncorrected, a skip drifts 2.6 % of the
distance sideways and Stanley sits ~0.2 m right of the line at speed. On the car (2026-12-14) the mount is solid but the lidar sits visibly turned on it by
~0.5-1.5 deg (one side closer to the camera mount), probably uneven screws; left as is. `laser_yaw_offset_deg` (`localize.yaml`, 0 until
the "before" recordings) fixes it. Replayed on 28 braking events (11 laps, 12 runs each):

| Setup | Lost | Sideways while braking: median / p95 / worst | `214138` crash |
| --- | --- | --- | --- |
| skip, offset 0 (on the car) | 0/336 | 0.20 / 0.37 / 0.38 m | 0.37 m |
| skip, offset 1.5 | 0/336 | 0.11 / 0.33 / 0.35 m (December laps: worst 0.19) | 0.15 m |
| `side_beams` +-60 deg, offset 1.5 | 0/336 | 0.13 / 0.18 / 0.22 m, heading p95 9 deg (skip 5) | 0.22 m |
| no gate | 60/336 | | 0.55 m |

Plan: skip + offset 1.5 first (one change, what the sim team asked for); `side_beams` is in the code as a fallback.
**On the car 2026-12-15 (`4b6381e`, offset 1.5, skip, `e7_fifth_v3-mu0475`, gains as 13 December):** `recording_20261215_020227` two flying laps
**20.95 / 20.96 s** (best so far; 21.27 before), no impact. Median offset from the line above 7 m/s 0.07 m right (0.23 / 0.17 m right on
`210623` / `210059`); every 10 m stretch moved 0.1-0.2 m left. A 3 m/s lap first (`..._015844_STANLEY_3ms`) was centred, no weaving.
Five clean laps for the sim team (20.95, 20.96, 20.97, 20.96, 21.03 s) in `..._020227` and `..._021125_CLEAN_LAPS`.
**Track `e7_fifth_v3-mu0475-hairpin` (`a66b5c5`, 2026-12-15):** the same line with only the hairpin re-solved (generator `33e1f68`,
`refine_raceline.py` follow option, not pushed): `..._022715_HAIRPIN` lap **20.60 s** (best), hairpin at 2.5 m/s on the line
(was 1.05), s44-70 5.83 s (6.23 on the old line), no impact (17 m/s²). One lap only; the car is set to this track.
Replay scripts and data: `runs/pf-replay-2026-12-13/` (git-ignored).
Not finished, not in the code: more runs first, then a new `braking_gate_mode` in `particle_filter.py`. **Don't drive at
10 m/s before that.** Car not checked after the hit.

Raceline `TRACK=e7_fifth_v3-refined-mu044` (generator `refine_raceline.py`): no corner driven yet. A closed-loop simulation with
Stanley and the measured lags gives 20.3 s against 20.8 s for `-mu0475` (21.27 s driven). Watch the third corner: 3.1 m/s, was 2.2.

## PSE fifth floor (2026-12-18, `TRACK=pse_fifth_floor_variation_1`, CCW)

| Bag (`recording_20261218_...`) | Setup | Result |
| --- | --- | --- |
| `212837_PSE_V1_3ms` | old 1.0 m line, 3 m/s | clean, 39.49 s |
| `213621_PSE_V1_6p5` | old line, 6.5 | hit at 4.2 m/s in the wiggles: the car can't turn 1.0 m (needs 1.3-2.4 m at 2-3 m/s) |
| `215003_PSE_V1_steerA` | steer-model line, 6.5 | clean, 32.79 s |
| `222626_PSE_V1_gainsched_10` | + gain schedule, 10 | straights clean at 9.8 m/s; pose flipped at the south-east corner |
| `223524_GATE1_8ms_1`, `231825_..._4` | 8 m/s | clean, 31.7-32.0 s laps (gate-1 recordings for the sim team) |
| `230246_PSE_V1_sidebeams_10` | side_beams gate (reverted `c245f3c`) | pose slid 1.5 m while braking; full lock at 7.4 m/s; spun, hit |
| `231335_..._3`, `232435_..._5` | 8 m/s | pose slid ~1 m north at x -8 at a steady 8 m/s; hit / stopped |
| `232100_PSE_V1_cap_10` | grip cap, 10 | south-east flip again, ran wide, touched at ~2 m/s |

- **Understeer** (15 Dec circles + these runs): steering = 0.324 κ + 0.05 a_y. Full-lock radius 1.06 m at 1.4 m/s,
  1.34 at 2.1, 2.0-2.4 at 3.0. Steering lag ~0.12 s. `/hal/ekf_odom` yaw rate matches the chassis gyro (0.99).
- **South-east flip:** braking from 9+ m/s the skip gate holds the scan off 1.3 s (~9 m) and it resumes at the
  corner, where the pose flips 1.1-1.4 rad (4 of 4 runs at 10; 3 of 9 passes at 8; 0 of 3 at 6.5).
- **Straight slide at x -8 to -5:** 600-800 scan points per scan there don't match the map in the bad runs
  (north side of the junction, (-6 to -3, 1.2 to 2.2)), a few hundred in good runs. Look for a door or people there.
- **Replays** (`runs/pf-replay-2026-12-18/`, git-ignored; `ev18.py` PSE events, `e7check.py` E7's 28 braking
  events): side_beams and "gate off" passed PSE but failed E7 or the car. Scan-once + theta 0.05: E7 0/336 lost,
  PSE south-east 8/24 (from 24/24), rec-5 slide 0/8, rec-3 slide still 7/8. Next: drive it at 8 m/s, then 10.

## PSE fifth floor, 19-21 December (`pse_fifth_floor_variation_1`)

Chassis IMU gyro in the EKF (`c006a1f`), lidar shim 1.3 deg, scan-once particle filter. Full run list, bags and
numbers: `runs/car-2026-12-19/sim_team_notes_2026-12-20.md` (git-ignored; on the CAR_BAGS stick).

- **Gate 1 done:** 4 clean ccw runs at 8 m/s, each over 45 s, laps 31.3-31.5 s.

**Stanley gain sets** (tried live with `ros2 param set`; **S10 is the car YAML's default since 2026-12-21**, was `k_h` 0.70, `k_e` 0.67, `k_ff` 0):

| Set | Values | Best result |
| --- | --- | --- |
| S4 | `k_e` 0.85, `k_ff` 0.20, `k_yaw` 0.05 | ccw: 30.4 s at 8, **29.7-29.9 s at 10**, least weave (0.043) |
| S5 | `k_h` 0.80, `k_e` 0.85, `k_ff` 0.15 | ccw 30.3 s at 10; cw 6.5 tight at the north-east S-bends |
| S10 | S5 with `k_ff` 0.30, understeer 0.035 | **cw clean 6.5 to 10 m/s, 30.0 s at 10**; tightest spot the east hairpin (4.5, 5.3) |

S10 was only driven cw and S4 only ccw: drive S10 ccw before relying on it there (S4 is the fallback).

- **Overtaking** (frenet at the sim team's values, Stanley capped at 4 m/s, the "mule" Slash driven by hand):
  about 18 clean passes on the long straight. Contacts came at the merge (the mule drops out of the scan alongside
  and behind, so the car merges back with it ~1 m behind) and in the bends (first seen at 2-3 m).
  `pass_merge_confirmation_grids` 3 is a candidate to raise; not tried.
- **Stanley has no wrong-way stop:** turned round after a contact, it drove into the wall at full lock.
- **LiDAR range on a low car:** the scan plane (~97 mm) passes under the mule's black glossy body (100-200 mm), so
  it vanishes past ~4 m; a matte skirt to the floor makes it visible at 6 m.
- **Camera:** images were off by mistake (`REALSENSE_MODE` unset = imu) from 20 Dec evening to overtaking run 3.
  Set `REALSENSE_MODE=depth` whenever the recordings need images.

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

**The car used to corner faster** (2026-12-13, same map and direction, per-corner comparison):

| | 5 Nov (`20261105_193240`, 5 m/s cap, no limiter) | 21 Nov (`_194250`, mu 0.45) | 1 Dec (`_194712`, mu 0.475) |
| --- | --- | --- | --- |
| Hairpin: slowest / planned | 2.05 / 2.08 m/s | 1.21 / 1.26 | 1.06 / 1.12 |
| Corner at (-1, 17): slowest | 2.63 m/s | 2.42 | 2.14 |
| Sustained lateral accel (0.3 s, gyro), best corner | 4.8 m/s^2 | 5.6 | 3.9 |
| Accel while the command is 0.5+ m/s ahead: median / while turning | (capped) | 3.2 / 2.9 m/s^2 | 2.1 / 1.0 |
| Full lap | 99 % of a lap in 28.8 s | 22.10 s | 23.22 s |

- **Limiter:** the launch and corner rules came in with `988d3c2` (27 Nov); exits got slower from then on.
- **Raceline:** the hairpin is planned at R 0.45 m and 1.1 m/s now, R 0.83 m and 2.1 m/s on 5 Nov. Re-solves at
  one grip give anything from R 0.45 to 0.94: solver luck. `max_steer_rad` 0.36-0.52 makes no difference;
  `mue` 0.55 gave 17.72 s and R 0.94, but 0.209 m of clearance (under the margin). Pick by hairpin shape too.
- **Grip:** 5.6 m/s^2 (5.2 on the accelerometer) is mu 0.53-0.57 reached in the hairpin (one pack, 3.455 kg).
  Whether the tyres were already slipping there isn't checked; the pull and circle tests settle it.

**Steering gave 0.67 of the angle asked for** (gyro against command, steady turns at walking speed): the servo gain was
wrong, so full lock is 0.35 rad and the tightest turn R 0.9 m, not 0.52 rad and 0.58 m. At 10 m/s runs tyre slip takes a
further share: got/asked 0.63 at 2 m/s, 0.42 at 4, 0.35 at 6 (old gain). Gain, limits and controller gains were rescaled
together. Still to do: Stanley has no curvature feedforward, so it needs error to hold a corner; add
`atan(L*k) + K_us*v^2*k` with `K_us` fitted from a 10 m/s bag with the new gain (about 0.003-0.007 rad per m/s^2 so far).
The raceline hairpin (R 0.45 m) is tighter than the car can turn.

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
recordings. A full pack measured 12.62 V on a multimeter (2026-12-13), while the VESC reads 12.8-12.9 V
on fresh packs, so it probably reads ~2 % high and `/hal/battery` overstates the charge. Not corrected:
it needs both readings at the same moment, on a full and a low pack.

Jetson pack by multimeter, 2026-12-13 (VESC off, Jetson idle plus image and colcon builds, stack not running):

| Time on | Pack | Per cell |
| --- | --- | --- |
| 0 (full charge) | 12.62 V | 4.21 V |
| 1 h 15 min | 11.68 V | 3.89 V (about 63 % on `vesc_battery`'s LiPo curve, if read at rest) |

It did not cut out in that time. The November cut-outs came at 11.6-12.0 V on the VESC, about 11.35-11.75 V real if it
reads 2 % high, so 11.7 V on the multimeter is the point to swap. The empty voltage is still not measured.
Fresh packs fitted 2026-12-13 about 19:50, both 12.58 V (4.19 V a cell): the start point for the next run.
2026-12-14 evening (Jetson, lidar and camera only, stack up, recordings): the Jetson restarted on its own about 23:50, probably a cut-out; the pack then read **11.05 V** (3.68 V a cell). The 11.7 V swap point stands.

**6. Weight.** Measured 2026-12-13: 3.455 kg with one pack, 3.822 kg with both (0.367 kg a pack). With one
pack the centre of gravity is about central; the second moves it left and lower (not measured: it shifts
by 9.6 % of the pack's own offset). The raceline profiles now say 3.822; the exported tracks were
solved at 3.74.

## cuVSLAM recordings (`REALSENSE_MODE=vslam`, preset `car_vslam`)

At zstd level 3 the camera node could not compress both infrared images at 60 Hz (40 Hz, one pair in
three dropped); level 1 fixed it. 2026-12-03 bags, all closed: `double_loop_test` (3.9 GB, 59.0 Hz),
`recording_20261203_202422` (2.4 GB, 59.8 Hz), `multi_loop_closure` (8.1 GB, 59.5 Hz) and the 25 s
test `vslam_zstd1_test_20261203`. About 1.1 GB per minute of recording.

## Car state (last checked 2026-12-21)

- Stack down. Checkout at `c006a1f`, action built in the dev container (rebuild after any recreate).
- `watod-config.local.sh`: `CONTROLLER=stanley`, `TRACK=pse_fifth_floor_variation_1`, **`DIRECTION=cw`**,
  `LOCAL_PLANNER=none`, `REALSENSE=true`, `REALSENSE_MODE=depth`, `CHASSIS_IMU=true`.
- Bags of 20-21 December are on the CAR_BAGS stick (verified by size); the power-cut overtaking run 4 is
  reindexed on the stick only.
- The mule's VESC settings: `~/vesc_configs_mule/` on the car.

## Car gotchas found in this work

- All checkouts on the car share the `:local` image tags. Before `./watod up`, check which
  checkout built them: `docker inspect -f '{{index .Config.Labels "org.watonomous.mono_dir"}}' <image>`.
- Bags are written by root: delete one with `docker exec -u root watod_wato-action_bringup_dev-1 rm -r /ws/bags/<dir>`
  (stack up) or `sudo rm -rf`; renaming its folder works without either.
- The car's host Python has no `mcap`: use `agents/scripts/bags/` (plain Python + numpy), piped over
  SSH. They also read bags left open by a power cut.
- Unplugging a mounted USB stick leaves a broken `/mnt/usb` (`sudo umount -l /mnt/usb`); the stick
  then comes back under another device name. The DataTraveler stick used so far writes at about 7 MB/s.

## Before this branch goes to `main`

- `~/vesc_configs/latest` and `backups` on the car are empty: save the VESC settings again.
- Done 2026-12-15: `just-execute` removed; experiment tracks and `stanley_controller.yaml.old`/`.old2` removed.
- Run `./watod test action action_bringup` and `./watod test interfacing` after the merge.
