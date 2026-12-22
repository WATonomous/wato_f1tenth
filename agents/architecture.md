# Architecture

How the repo is laid out, what runs where, and how data flows on `big_infra_update`
(ROS 2 Jazzy on the `wato_monorepo_template` infra). Step 3 of the migration adds platform
detection and the full topic contract; see the end of this file.

## Repo layout

```text
watod, watod-config.sh     docker compose wrapper and its documented defaults (personal: watod-config.local.sh)
watod_scripts/             env generation (.env), compose, test, bag, dev-env, build-base
modules/                   docker-compose.yaml (base) + dep, dev, test, watcloud overlays
docker/                    <module>.Dockerfile, template.Dockerfile (shared stages), base/ (base image layers)
src/<module>/              ROS 2 packages grouped by module; each module has <module>_bringup
src/wato_test/             Catch2 test helpers (add_wato_test)
src/wato_msgs/             messages shared across modules (ReferenceTrack, TrackWidth, PlannerDecision), copied into each image that uses them
docs/mppi/                 MPPI notes from mppi_test (run procedure, debugging, system overview)
tools/                     separate repos cloned by `watod tools`, git-ignored: raceline generator, model farm, asd-dev
agents/                    these docs
```

## Modules and containers

Each module is its own image and container (`<module>_bringup`). `ACTIVE_MODULES` picks which
start; `infrastructure` always starts. Append `:dev` for a dev container with `src/<module>`
mounted at `/ws/src/<module>`.

| Module | Packages | Runs |
| --- | --- | --- |
| `infrastructure` | `infrastructure_bringup`, `f1tenth_msgs`, `system_monitor`, `tf_static_relay`, `vision_msgs_markers`, `wato_lifecycle_manager` | Foxglove bridge (port `uid*20 + 2`), TF relays, `system_monitor` (`/system/status`, and on the car `/system/power` plus the black box: `workflows/power.md`); builds `vesc_msgs` and `wato_msgs` so Foxglove can decode them |
| `interfacing` | `vesc` (vesc_driver, vesc_ackermann, vesc_msgs), `vesc_battery`, `teleop_utils`, `ackermann_mux`, `drive_status`, `safety_system` (`safety_node`); RealSense driver (apt) | car: VESC, Hokuyo; both: teleop (`TELEOP`: gamepad over USB or Bluetooth, or keyboard), mux, base_link->laser, RealSense IMU with `REALSENSE=true`; sim: Foxglove teleop panel (`/cmd_vel`) |
| `world_modeling` | `particle_filter` (+ range_libc), `ackermann_ekf`, `global_planner`, `costmap`, `race_tracks` (data, also copied into `action`) | car: PF + map server; both: global planner, costmap when `LOCAL_PLANNER` is set; optional EKF, mapping, RViz |
| `action` | `action_bringup`, `pure_pursuit`, `stanley_controller`, `frenet_planner`, `mppi_example` (JAX), `mppi_cpp`, `mppi_bringup`, `opponent_predictor`, `recon_lanes` | one controller (`CONTROLLER`: pure pursuit by default, Stanley, MPPI untested) and optionally a local planner (`LOCAL_PLANNER`); see `workflows/add-controller.md`. `recon.launch.yaml` drives the reconstruction lanes instead: `workflows/recon-lanes.md` |
| `sim` | `sim_bringup`, `sim_util`, AutoDRIVE `autodrive_roboracer` (fetched at build) | AutoDRIVE bridge (port 4567) + sim adapter |
| `perception` | `perception_bringup` | nothing yet |

Bringup launch files read environment variables written to `modules/.env` by `watod`:

| Variable | Values | Effect |
| --- | --- | --- |
| `PLATFORM` | detected: `car` on a Jetson, else `sim` | which `config/<platform>/` YAML, which nodes start, default `ACTIVE_MODULES` |
| `MAPPING` | `false` (default), `true` | slam_toolbox instead of localization; sim drops its static map->odom |
| `CONTROLLER` | `pure_pursuit` (default), `stanley`, `mppi`, `none` | controller in `action`: `action_bringup/launch/controllers/<name>.launch.yaml` |
| `LOCAL_PLANNER` | `none` (default), `frenet` | local planner in `action`: `action_bringup/launch/local_planners/<name>.launch.yaml`; any value but `none` also starts the costmap |
| `TELEOP` | `gamepad` (default), `keyboard` | `/joy` source for `joypad_node` in `interfacing`: `joy_node`, or `keyboard_joy_node` started with `./watod teleop` |
| `TRACK` | `wato_office` (car default), `autodrive` (sim default), `e7_fifth_v3`, `e7_fifth_v3-mu0475`, `e7_fifth_v3-mu0475-hairpin` (the car's track on the E7 hallway loop), `e7_fifth_big`, `pse_fifth_floor_variation_1` | map and raceline: `race_tracks/tracks/<name>/` |
| `DIRECTION` | empty (default), `ccw`, `cw` | which way round: `raceline_<dir>.csv` (and `raceline_mppi_<dir>.csv`); empty = the track's `raceline.csv` |
| `REALSENSE` | `false` (default), `true` | RealSense driver in `interfacing`; IMU on `/camera/camera/imu` |
| `IMU` | `auto` (default), `realsense`, `vesc`, `none` | source of `/hal/imu` (auto: RealSense on the car with `REALSENSE=true`, AutoDRIVE in sim) |
| `LOCALIZATION` | `auto` (default), `pf`, `truth`, `none` | source of `/hal/localization/odom` (auto: `pf` on the car, `truth` in sim) |
| `GPU` | detected: `nvidia` or `none` | GPU or CPU base for `action`, `perception`, `world_modeling`; `nvidia` on a PC adds the GPU overlay |
| `REALSENSE_MODE` | `imu` (default), `depth`, `data`, `vslam` | RealSense streams: `interfacing_bringup/config/realsense_modes/<name>.yaml` (depth: color 640x480 + depth 848x480 @ 30 Hz; data: the same synced, for datasets; vslam: infra1/2 640x360 @ 60 Hz, emitter off, for cuVSLAM) |
| `REALSENSE_ALIGN` | `auto` (default), `true`, `false` | depth aligned to color (`aligned_depth_to_color`); auto = on in `data` mode only (costs about 30% of a core) |
| `REALSENSE_IMAGES` | `false` (default), `true` | older switch: `true` = `REALSENSE_MODE=depth` when the mode is unset |
| `BAG_PRESET` | the platform (`car`/`sim`); `car_data` on the car with aligned depth on (data mode, or depth with `REALSENSE_ALIGN=true`), `car_vslam` in vslam mode | topics `watod bag record` records with none given |
| `BAG_CPUSET` | `4,5` on the car, empty elsewhere | CPUs the bag recorder container may use |
| `PF_VIZ` | `false` (default), `true` | particle filter `/pf/viz/*` debug topics (cost it CPU per update) |

With `ACTIVE_MODULES` unset, `watod` runs the full stack for the platform: `interfacing
world_modeling action` on the car, plus `sim` on a PC.

Overlays (`watod_scripts/watod-compose.sh`): `PLATFORM=car` adds `modules/docker-compose.car.yaml`
(host `/dev`, privileged, nvidia runtime for the GPU modules, and DDS over loopback only:
`docker/config/cyclonedds_car.xml`, so the Wi-Fi roaming can't cut the nodes off from each other). On a PC, `/dev/input` adds
`modules/docker-compose.pc.yaml` (gamepad), and `GPU=nvidia` adds `modules/docker-compose.gpu.yaml`
(GPU for `world_modeling`, `action`, `perception`). If a PC has an NVIDIA GPU but Docker has no
nvidia runtime, `watod` warns and runs CPU-only.

Images: `infrastructure`, `interfacing` and `sim` use the CPU base. `world_modeling`, `action` and
`perception` pick their base per architecture: x86 CPU or CUDA 12.9 + TensorRT, Jetson CUDA 12.8 +
TensorRT on arm64. All bases are built locally with `./watod build-base` for now.

RealSense: x86 uses the apt `librealsense2`. On arm64 the `interfacing` image rebuilds the same
version with the RSUSB (libusb) backend over it and holds the apt package, because JetPack kernels
lack the `hid_sensor` IIO drivers the kernel backend needs for the D435i IMU.

## Sim data flow

All shared topics are the `/hal/*` contract (`workflows/sim-to-car.md`).

```text
AutoDRIVE simulator (host) <-> autodrive_bridge (sim)   /autodrive/roboracer_1/*
  /autodrive/roboracer_1/lidar          -> scan_remap_node     -> /hal/scan
  /autodrive/roboracer_1/imu            -> imu_remap_node      -> /hal/imu
  /tf + /autodrive/roboracer_1/odom     -> fake_odom_node      -> /hal/odom, /hal/localization/odom (ground truth)
  static map -> odom                                           (stands in for the PF)
  /hal/drive/{ebrake,teleop,keyboard,autonomy} -> ackermann_mux -> /hal/ackermann_cmd
  /hal/ackermann_cmd                    -> ackermann_converter -> /autodrive/roboracer_1/{throttle,steering}_command
  raceline CSV -> global_planner -> /global_planner/path
  /global_planner/path + /hal/localization/odom + /hal/odom + /hal/dead_man_switch -> pure_pursuit -> /hal/drive/autonomy
```

## Car data flow (`PLATFORM=car`)

```text
Hokuyo (Ethernet 192.168.0.10) -> urg_node                     -> /hal/scan
/hal/scan                      -> scan_intensity_filter        -> /hal/filter_scan (dim points dropped; the particle filter's input)
VESC (/dev/sensors/vesc)       -> vesc_driver + vesc_to_odom   -> /hal/odom, sensors/imu (no odom TF on the car: the EKF has it)
RealSense D435i (USB)          -> realsense2_camera            -> /hal/imu (IMU=realsense)
PhidgetSpatial MOT0110 (USB)   -> phidgets_spatial (component) -> /hal/imu_chassis (CHASSIS_IMU=true, raw, 500 Hz)
VESC /sensors/core             -> vesc_battery                 -> /hal/battery (3S 5000 mAh pack)
/hal/odom + /hal/imu           -> ackermann_ekf (ekf)          -> /hal/ekf_odom, TF odom->base_link (wheel speed + gyro yaw rate)
/hal/filter_scan + /hal/ekf_odom + map -> particle_filter      -> /hal/localization/odom, TF map->odom
/joy                           -> joypad_node (gamepad_node)   -> /hal/drive/teleop, /hal/dead_man_switch, /control/mode,
                                                                  /control/teleop (toggles and triggers, for Foxglove)
/hal/drive/*                   -> ackermann_mux                -> /hal/ackermann_cmd -> ackermann_to_vesc -> VESC
                                                                  (+ /control/speed_limiter: asked vs limited speed)
                                                                  /control/active_input (which input is in control)
/control/* + dead man + cmd    -> drive_status                 -> /control/status (the status panel)
/global_planner/path + /hal/localization/odom + /hal/odom -> pure_pursuit -> /hal/drive/autonomy
```

Since 2026-11-12 the car runs the EKF (`ekf` defaults to on on the car) and the particle filter reads
`/hal/filter_scan` and `/hal/ekf_odom`, against the localization lag under hard braking. The EKF owns
the `odom -> base_link` TF there (`vesc.yaml` `publish_tf: false`): turning it off (`ekf:=false`) needs
`publish_tf: true` and `odometry_topic: /hal/odom` back. The particle filter's braking gate
(`braking_gate_*` in `localize.yaml`) is on, in `skip` mode from 6 m/s (`agents/status/localization-fix.md`). No e-brake (`ebrake:=true` switches it on; the
mux keeps its slot at priority 100).

Mux priorities: e-brake 100, teleop 50, keyboard (Foxglove panel) and autonomy 25 (0.2 s timeouts), in
`interfacing_bringup/config/{car,sim}/mux.yaml`. Gamepad buttons toggle: X = manual (wins), R1 =
autonomy dead man, O = reverse (throttle then reverses at a fixed `reverse_speed`), square = 1 m/s
pit limit; `/control/status` (`f1tenth_msgs/ControlStatus`) says who has control in one word
(`AUTONOMY`, `STOPPED`, `MANUAL`, `KEYBOARD`, `EBRAKE`, `NO_COMMAND`), plus the track, direction and controller.
`/control/teleop` (`TeleopState`) and `/control/speed_limiter` (`SpeedLimiterStatus`) feed the Foxglove Drive
tab (10 Hz, best effort). The full gamepad guide is `src/interfacing/teleop_utils/README.md`.

On the car, `ackermann_to_vesc` limits how fast the commanded speed changes, for every input:
`max_accel` 3.3 m/s^2 speeding up, `max_decel` 4.0 m/s^2 slowing down, and it brakes to a stop if
no command arrives for `cmd_timeout` (0.5 s). Settings in `interfacing_bringup/config/car/vesc.yaml`.

Teleop (`TELEOP`): `joypad_node` is the only teleop logic (mux input `/hal/drive/teleop`, dead man,
`/control/mode`, BLOCKED, the 0.5 s `/joy` watchdog). Its `/joy` comes from `joy_node` (gamepad) or
`keyboard_joy_node` (keyboard), never both. The keyboard publishes the Joy a pad would: w/s = R2/L2,
a/d = left stick, q/e = speed level, space = X, f = R1, r = O (reverse), p = square (pit limit).
It reads keys from a terminal, so
`./watod teleop` starts it with `docker exec -it` (also over SSH on the car) and stops it when that
terminal or SSH session ends. A terminal has no key-up, so a key counts as held until its repeats stop.
The reader pings the terminal (`ESC [ 5 n`) and releases X and R1 if it stops answering for 1 s
(a network drop over SSH). The keyboard has no handheld stop, so on the car it may not arm autonomy
(`allow_autonomy: false` in `interfacing_bringup/config/car/keyboard_teleop.yaml`; true in sim).

## TF tree

`map -> odom -> base_link -> laser` (and `base_link -> camera_link -> camera_*` with `REALSENSE=true`)

- `map -> odom`: static identity in sim; the particle filter on the car; slam_toolbox when mapping.
- `odom -> base_link`: the simulator in sim; the EKF on the car (`vesc_to_odom` when the EKF is off).
- `base_link -> laser`: static, x 0.27 m, z 0.11 m, from `interfacing` on both.
- `base_link -> camera_link`: static, x 0.27 m, z 0.15 m (lens measured 4 cm above the lidar window, camera level), from
  `interfacing` when the RealSense runs. The driver adds `camera_imu_optical_frame` and friends
  under `camera_link` (`base_frame_id: link`, because the driver prefixes the camera name).

## Config locations

| What | Where |
| --- | --- |
| mux, VESC, Hokuyo | `interfacing_bringup/config/{car,sim}/` |
| lidar intensity filter (`/hal/filter_scan`, cutoff tuned on one track) | `interfacing_bringup/config/car/scan_filter.yaml` |
| VESC motor settings (PID, Max ERPM, launch, braking) | on the VESC itself, not in the repo: `workflows/vesc-firmware.md`, scripts in `agents/scripts/vesc/` |
| PF, global planner, RViz | `world_modeling_bringup/config/{car,sim}/`, `rviz/` |
| track maps and racelines (`TRACK`) | `race_tracks/tracks/<track>/` (see its README) |
| pure pursuit | `action_bringup/config/{car,sim}/pure_pursuit.yaml` |
| Stanley | `action_bringup/config/{car,sim}/stanley_controller.yaml` (see `stanley_controller/README.md`) |
| gamepad mapping | `teleop_utils/config/joypad_config.yaml` (also read by the keyboard); controls, hand-over and troubleshooting in `teleop_utils/README.md` |
| keyboard speed levels, key hold times | `teleop_utils/config/keyboard_config.yaml` |
| battery (cells, capacity, warn/critical) | `interfacing_bringup/config/car/battery.yaml` |
| Foxglove layouts | `config/car.json`, `config/sim.json` at the repo root: Drive (who drives, gamepad toggles, triggers, speed asked/limited/measured, drive/Jetson/total power, 3D track with TF), System (computer, power, VESC, log), Lidar (scan by intensity, intensity and range per beam, car), Camera (color + depth, car); `infrastructure_bringup/config/foxglove/battery.json`. Import in Foxglove: Layouts > Import |
| MPPI | `mppi_cpp/config/params_e7.yaml`, `mppi_bringup/config/` |

## Contract check

`./watod contract` checks the running stack against the `/hal/*` contract; `./watod test sim
sim_bringup` replays a recorded AutoDRIVE bag through the sim adapter. See `workflows/sim-to-car.md` for the contract rules.
