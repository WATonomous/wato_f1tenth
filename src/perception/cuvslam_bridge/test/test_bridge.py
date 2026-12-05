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
"""Unit tests that need neither cuVSLAM, a GPU nor a bag."""

import gzip
import math
import os
import struct
from types import SimpleNamespace

import numpy as np
import pytest

from cuvslam_bridge import geometry, images, rig

CONFIG = os.path.join(
    os.path.dirname(__file__),
    "..",
    "..",
    "perception_bringup",
    "config",
    "car",
    "cuvslam.yaml",
)


# --- geometry ---------------------------------------------------------------


def test_quat_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q = q if q[3] >= 0 else -q
        np.testing.assert_allclose(
            geometry.matrix_to_quat(geometry.quat_to_matrix(q)), q, atol=1e-9
        )


def test_invert():
    m = geometry.make_transform((0.1, 0.2, 0.3, 0.9), (1.0, -2.0, 0.5))
    np.testing.assert_allclose(m @ geometry.invert(m), np.eye(4), atol=1e-12)


def _optical_tree():
    """base_link -> camera_link (x 0.27, z 0.15) -> camera_infra1_optical_frame (ROS optical)."""
    tree = geometry.StaticTfTree()
    tree.add(
        "base_link",
        "camera_link",
        geometry.make_transform((0, 0, 0, 1), (0.27, 0, 0.15)),
    )
    # optical frame: z forward, x right, y down = rotation (-90 deg about z, then -90 about x)
    q_optical = (-0.5, 0.5, -0.5, 0.5)
    tree.add(
        "/camera_link",
        "camera_infra1_optical_frame",
        geometry.make_transform(q_optical, (0, 0, 0)),
    )
    return tree


def test_tf_lookup_optical_axes():
    base_t_opt = _optical_tree().lookup("base_link", "camera_infra1_optical_frame")
    np.testing.assert_allclose(base_t_opt[:3, 3], [0.27, 0, 0.15], atol=1e-12)
    # optical z (forward) is base x; optical x (right) is base -y; optical y (down) is base -z
    np.testing.assert_allclose(base_t_opt[:3, 2], [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(base_t_opt[:3, 0], [0, -1, 0], atol=1e-12)
    np.testing.assert_allclose(base_t_opt[:3, 1], [0, 0, -1], atol=1e-12)


def test_tf_lookup_disconnected():
    tree = _optical_tree()
    tree.add("odom", "base_footprint", np.eye(4))
    with pytest.raises(LookupError):
        tree.lookup("base_footprint", "camera_link")


def test_rig_motion_becomes_base_motion():
    """Camera moving 1 m forward (+z optical) and turning left = base_link +x and +yaw."""
    base_t_rig = _optical_tree().lookup("base_link", "camera_infra1_optical_frame")
    rig_t_base = geometry.invert(base_t_rig)
    yaw = math.radians(30)
    # turning left is a rotation of -yaw about the optical y axis (y points down)
    q = (0.0, -math.sin(yaw / 2), 0.0, math.cos(yaw / 2))
    world_t_rig = geometry.make_transform(q, (0.0, 0.0, 1.0))
    base_motion = base_t_rig @ world_t_rig @ rig_t_base
    assert geometry.yaw_of(base_motion) == pytest.approx(yaw)
    # the camera is 0.27 m ahead of base_link, so base_link moves 1 m forward plus the lever arm
    expected = np.array([0.27 + 1.0, 0.0, 0.0]) - geometry.quat_to_matrix(
        (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))
    ) @ np.array([0.27, 0, 0])
    np.testing.assert_allclose(base_motion[:3, 3], expected, atol=1e-9)


# --- images -----------------------------------------------------------------


def _zstd_payload(img, encoding="mono8", step=None):
    h, w = img.shape
    step = step or w
    rows = np.zeros((h, step), np.uint8)
    rows[:, :w] = img
    enc = encoding.encode()
    header = struct.pack("<IIBII", h, w, 0, step, len(enc)) + enc
    return header + gzip.compress(rows.tobytes())


def test_decode_zstd_transport():
    img = np.arange(6 * 8, dtype=np.uint8).reshape(6, 8)
    np.testing.assert_array_equal(images.decode_zstd_transport(_zstd_payload(img)), img)


def test_decode_zstd_transport_padded_step():
    img = np.full((4, 5), 7, np.uint8)
    out = images.decode_zstd_transport(_zstd_payload(img, step=8))
    np.testing.assert_array_equal(out, img)


def test_decode_rejects_depth():
    img = np.zeros((2, 2), np.uint8)
    with pytest.raises(ValueError):
        images.decode_zstd_transport(_zstd_payload(img, encoding="16UC1"))


def test_to_array_image_and_compressed():
    img = np.arange(12, dtype=np.uint8).reshape(3, 4)
    raw = SimpleNamespace(
        height=3, width=4, step=4, encoding="mono8", data=img.tobytes()
    )
    np.testing.assert_array_equal(images.to_array(raw), img)
    comp = SimpleNamespace(format="zstd", data=_zstd_payload(img))
    np.testing.assert_array_equal(images.to_array(comp), img)
    with pytest.raises(ValueError):
        images.to_array(SimpleNamespace(format="jpeg", data=b""))


# --- rig --------------------------------------------------------------------


def _info(fx=316.0, cx=320.5, cy=180.25, tx=0.0, width=640, height=360):
    p = [fx, 0.0, cx, tx, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return SimpleNamespace(width=width, height=height, p=p)


def test_stereo_from_infos():
    left, right, baseline = rig.stereo_from_infos(_info(), _info(tx=-316.0 * 0.05), 0.4)
    assert baseline == pytest.approx(0.05)
    assert left.cx == pytest.approx(320.5)
    assert right.cx == pytest.approx(320.9)
    assert (right.width, right.height) == (640, 360)


def test_baseline_sanity_check():
    with pytest.raises(ValueError):
        rig.stereo_from_infos(_info(), _info(tx=0.0))  # left info given twice


def test_car_config_loads():
    params = rig.load_params(CONFIG)
    assert params["right_cx_offset_px"] == pytest.approx(0.4)
    assert params["slam"]["planar_constraints"] is True
    assert params["odometry"]["odometry_mode"] == "multicamera"


def test_image_topic():
    base = "/camera/camera/infra1/image_rect_raw"
    assert rig.image_topic(base, "raw") == base
    assert rig.image_topic(base, "zstd") == base + "/zstd"


def test_rig_to_base_round_trip():
    frames = rig.RigToBase(
        _optical_tree().lookup("base_link", "camera_infra1_optical_frame")
    )
    m = geometry.make_transform((0.0, 0.0, 0.3826834, 0.9238795), (2.0, -1.0, 0.0))
    np.testing.assert_allclose(frames.to_base(frames.to_rig(m)), m, atol=1e-9)
    # the rig at its own origin is base_link at the map origin
    np.testing.assert_allclose(frames.to_base(np.eye(4)), np.eye(4), atol=1e-12)


def test_car_config_keys_are_node_parameters():
    """A key the node does not declare would be silently ignored by ROS."""
    from cuvslam_bridge.node import PARAMS

    def flat(d, prefix=""):
        for k, v in d.items():
            if isinstance(v, dict):
                yield from flat(v, f"{prefix}{k}.")
            else:
                yield prefix + k

    bag_only = {"bag_image_transport", "slam.enabled"}
    unknown = set(flat(rig.load_params(CONFIG))) - set(PARAMS) - bag_only
    assert not unknown, (
        f"keys in cuvslam.yaml that cuvslam_node does not declare: {unknown}"
    )


def test_fix_jump():
    from cuvslam_bridge.node import jump

    a = geometry.make_transform((0, 0, 0, 1), (1.0, 2.0, 0.0))
    yaw = math.radians(20)
    b = a @ geometry.make_transform(
        (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)), (0.3, 0.4, 0)
    )
    step_m, step_deg = jump(a, b)
    assert step_m == pytest.approx(0.5)
    assert step_deg == pytest.approx(20.0)
