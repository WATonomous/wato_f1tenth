# cuvslam_bridge

cuVSLAM (NVIDIA's GPU stereo visual SLAM, [nvidia-isaac/cuVSLAM](https://github.com/nvidia-isaac/cuVSLAM))
on the RealSense D435i infrared pair. For now it holds the offline bag runner; the live node comes next.

- Library: the `cuvslam` Python package (v17.0.1), installed by `docker/perception.Dockerfile`
  (GPU images only; on the Jetson the binding is compiled for Python 3.12 against NVIDIA's Orin build).
- Settings: `perception_bringup/config/car/cuvslam.yaml` (topics, frames, cuVSLAM options, and the
  +0.40 px right-camera principal point correction for our D435i's depth over-read).

## Offline run on a bag

Record with `REALSENSE=true REALSENSE_MODE=vslam` (bag preset `car_vslam`: infra1/2 at 640x360,
60 Hz, emitter off, plus `/tf_static` and the `/hal` odometry). Then, in a perception container
on the car (`ACTIVE_MODULES="perception:dev"`, bags mounted):

```bash
ros2 run cuvslam_bridge cuvslam_bag /path/to/bag --out /path/to/results [--save-map]
```

Every stereo pair is tracked, so the reported per-frame time says whether the Jetson keeps up with
the camera live (`track_fps` vs `camera_fps` in `summary.yaml`). Options: `--start S`,
`--duration S`, `--frame-step 2` (track at 30 Hz), `--params other.yaml`.

Outputs (TUM trajectories of `base_link`, comparable with [evo](https://github.com/MichaelGrupp/evo)):
`vo.tum` (odometry), `slam.tum` (after the last loop closure), `slam_live.tum` (as published live),
`ref_hal_odom.tum` / `ref_hal_localization_odom.tum` (the bag's own), `summary.yaml`, and `map/`.

## Frames

The cuVSLAM rig is the left infrared optical frame (OpenCV axes); the runner converts poses to
`base_link` with the bag's `/tf_static`, and starts at identity at the first tracked frame.
