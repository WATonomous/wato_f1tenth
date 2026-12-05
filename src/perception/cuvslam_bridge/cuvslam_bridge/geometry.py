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
"""Rigid transforms (4x4 numpy matrices) and a static TF tree. No ROS or cuVSLAM needed.

Quaternions are (x, y, z, w), the order used by both ROS and cuVSLAM.
"""

import numpy as np


def quat_to_matrix(q):
    x, y, z, w = (float(v) for v in q)
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        raise ValueError("zero quaternion")
    s = 2.0 / n
    return np.array(
        [
            [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
            [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
            [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
        ]
    )


def matrix_to_quat(r):
    """Rotation matrix -> unit quaternion (x, y, z, w) with w >= 0."""
    r = np.asarray(r, dtype=float)
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [
            (r[2, 1] - r[1, 2]) / s,
            (r[0, 2] - r[2, 0]) / s,
            (r[1, 0] - r[0, 1]) / s,
            0.25 * s,
        ]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        q = [
            0.25 * s,
            (r[0, 1] + r[1, 0]) / s,
            (r[0, 2] + r[2, 0]) / s,
            (r[2, 1] - r[1, 2]) / s,
        ]
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        q = [
            (r[0, 1] + r[1, 0]) / s,
            0.25 * s,
            (r[1, 2] + r[2, 1]) / s,
            (r[0, 2] - r[2, 0]) / s,
        ]
    else:
        s = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        q = [
            (r[0, 2] + r[2, 0]) / s,
            (r[1, 2] + r[2, 1]) / s,
            0.25 * s,
            (r[1, 0] - r[0, 1]) / s,
        ]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def make_transform(q, t):
    m = np.eye(4)
    m[:3, :3] = quat_to_matrix(q)
    m[:3, 3] = [float(v) for v in t]
    return m


def split_transform(m):
    """4x4 -> (quaternion xyzw, translation)."""
    return matrix_to_quat(m[:3, :3]), np.array(m[:3, 3])


def invert(m):
    out = np.eye(4)
    rt = m[:3, :3].T
    out[:3, :3] = rt
    out[:3, 3] = -rt @ m[:3, 3]
    return out


def yaw_of(m):
    """Heading about +z (ROS frames) of a 4x4 transform."""
    return float(np.arctan2(m[1, 0], m[0, 0]))


class StaticTfTree:
    """The /tf_static tree: parent_T_child per child frame."""

    def __init__(self):
        self._parent = {}  # child -> (parent, parent_T_child)

    def add(self, parent, child, transform):
        self._parent[child.lstrip("/")] = (parent.lstrip("/"), transform)

    def add_tf_message(self, msg):
        """Add every transform of a tf2_msgs/TFMessage."""
        for tf in msg.transforms:
            r, t = tf.transform.rotation, tf.transform.translation
            self.add(
                tf.header.frame_id,
                tf.child_frame_id,
                make_transform((r.x, r.y, r.z, r.w), (t.x, t.y, t.z)),
            )

    def _to_root(self, frame):
        """(root frame, root_T_frame)."""
        m = np.eye(4)
        seen = set()
        while frame in self._parent:
            if frame in seen:
                raise ValueError(f"TF loop at {frame}")
            seen.add(frame)
            parent, parent_t_frame = self._parent[frame]
            m = parent_t_frame @ m
            frame = parent
        return frame, m

    def lookup(self, target, source):
        """target_T_source, or raise LookupError if they are not connected."""
        root_a, root_t_target = self._to_root(target.lstrip("/"))
        root_b, root_t_source = self._to_root(source.lstrip("/"))
        if root_a != root_b:
            raise LookupError(
                f"no static TF between {target} and {source} (roots {root_a}, {root_b})"
            )
        return invert(root_t_target) @ root_t_source
