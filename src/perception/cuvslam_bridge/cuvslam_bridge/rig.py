# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Stereo rig from camera_info, and a cuVSLAM Tracker from the YAML parameters.

The rig frame is the left camera's optical frame (OpenCV axes: x right, y down, z forward), so
the right camera sits at (+baseline, 0, 0). cuVSLAM is imported only by the functions that need
it, so the rest can be tested without it.
"""

from dataclasses import dataclass

import yaml

from cuvslam_bridge import geometry

# D435 baselines are 50 mm; anything far off means a wrong camera_info
MIN_BASELINE_M = 0.02
MAX_BASELINE_M = 0.2


@dataclass
class PinholeCamera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


def camera_from_info(info, cx_offset_px=0.0):
    """Rectified pinhole camera from a CameraInfo's projection matrix P (rows of 4)."""
    p = list(info.p)
    if len(p) != 12 or p[0] <= 0.0:
        raise ValueError("camera_info has no projection matrix P")
    return PinholeCamera(
        width=int(info.width),
        height=int(info.height),
        fx=float(p[0]),
        fy=float(p[5]),
        cx=float(p[2]) + float(cx_offset_px),
        cy=float(p[6]),
    )


def baseline_from_info(right_info):
    """Stereo baseline in metres from the right camera's P: P[3] = -fx * baseline."""
    p = list(right_info.p)
    baseline = abs(float(p[3]) / float(p[0]))
    if not MIN_BASELINE_M <= baseline <= MAX_BASELINE_M:
        raise ValueError(
            f"stereo baseline {baseline:.4f} m from the right camera_info P[3] is outside "
            f"[{MIN_BASELINE_M}, {MAX_BASELINE_M}] m: is right_info_topic the infra2 camera_info?"
        )
    return baseline


def stereo_from_infos(left_info, right_info, right_cx_offset_px=0.0):
    """(left PinholeCamera, right PinholeCamera, baseline m)."""
    left = camera_from_info(left_info)
    right = camera_from_info(right_info, right_cx_offset_px)
    if (left.width, left.height) != (right.width, right.height):
        raise ValueError("left and right images differ in size")
    return left, right, baseline_from_info(right_info)


def image_topic(base, transport):
    """Image topic for an image_transport transport ("raw", "zstd", ...)."""
    return base if transport in ("", "raw") else f"{base.rstrip('/')}/{transport}"


def pose_to_transform(pose):
    """cuvslam.Pose -> 4x4 (OpenCV axes, as cuVSLAM gives it)."""
    return geometry.make_transform(pose.rotation, pose.translation)


def transform_to_pose(cuvslam, transform):
    q, t = geometry.split_transform(transform)
    return cuvslam.Pose(
        rotation=[float(v) for v in q], translation=[float(v) for v in t]
    )


class RigToBase:
    """Converts cuVSLAM rig poses (OpenCV, world = rig at the start) to base_link poses (ROS axes).

    base_t_rig is the static transform base_link -> left optical frame. A cuVSLAM world_T_rig
    becomes map_T_base = base_t_rig @ world_T_rig @ rig_t_base, so the map frame is where
    base_link was when the map started.
    """

    def __init__(self, base_t_rig):
        self.base_t_rig = base_t_rig
        self.rig_t_base = geometry.invert(base_t_rig)

    def to_base(self, world_t_rig):
        return self.base_t_rig @ world_t_rig @ self.rig_t_base

    def to_rig(self, map_t_base):
        return self.rig_t_base @ map_t_base @ self.base_t_rig


def load_params(path):
    """The ros__parameters of a ROS parameter YAML file (its first node entry)."""
    with open(path) as f:
        doc = yaml.safe_load(f)
    for entry in doc.values():
        if isinstance(entry, dict) and "ros__parameters" in entry:
            return entry["ros__parameters"]
    raise ValueError(f"{path}: no ros__parameters")


def _enum(enum_cls, name):
    for member_name, member in enum_cls.__members__.items():
        if member_name.lower() == str(name).lower():
            return member
    raise ValueError(f"{name!r} is not one of {list(enum_cls.__members__)}")


def _apply(config, values, enums, section):
    for key, value in values.items():
        if not hasattr(config, key):
            raise ValueError(f"unknown cuVSLAM {section} setting {key!r}")
        setattr(config, key, _enum(enums[key], value) if key in enums else value)


def make_tracker(cuvslam, left, right, baseline, params):
    """cuvslam.Tracker for the stereo pair. `params` is the ros__parameters dict."""
    pose = cuvslam.Pose
    cameras = [
        cuvslam.Camera(
            size=(left.width, left.height),
            principal=(left.cx, left.cy),
            focal=(left.fx, left.fy),
            rig_from_camera=pose(rotation=[0, 0, 0, 1], translation=[0, 0, 0]),
        ),
        cuvslam.Camera(
            size=(right.width, right.height),
            principal=(right.cx, right.cy),
            focal=(right.fx, right.fy),
            rig_from_camera=pose(rotation=[0, 0, 0, 1], translation=[baseline, 0, 0]),
        ),
    ]
    rig = cuvslam.Rig(cameras=cameras)

    tracker_cls = cuvslam.Tracker
    odom_cfg = tracker_cls.OdometryConfig()
    _apply(
        odom_cfg,
        params.get("odometry", {}),
        {
            "odometry_mode": tracker_cls.OdometryMode,
            "multicam_mode": tracker_cls.MulticameraMode,
        },
        "odometry",
    )

    slam_values = dict(params.get("slam", {}))
    slam_cfg = None
    if slam_values.pop("enabled", True):
        slam_cfg = tracker_cls.SlamConfig()
        _apply(slam_cfg, slam_values, {}, "slam")

    return tracker_cls(rig, odom_cfg, slam_cfg)
