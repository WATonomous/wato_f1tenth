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
"""Drive the reconstruction lanes one after the other. The logic only, no ROS: node.py feeds it.

Each lane is one path: it starts at the car, moves over to the lane within a few metres, then a full lap
of the lane is driven. The car stops for a pause, and the next lane starts from where it stands.
"""

import csv

import numpy as np

from recon_lanes.path import curvature, normals

WAITING, DRIVING, PAUSED, DONE = "waiting", "driving", "paused", "done"
WINDOW = 40  # points searched ahead of the car for its place on the path, like Stanley
LOST_M = 1.5  # farther from the path than this: look for the car on the whole path
OTHER_LEG_M = (
    0.6  # a new path is only sent where no other part of the lane is this close
)


def load_lanes(path):
    """{name: (points, room to the inner edge, room to the outer edge)} from recon_lanes.csv, counter-clockwise."""
    rows = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.setdefault(r["lane"], []).append(
                [float(r[k]) for k in ("x_m", "y_m", "inner_m", "outer_m")]
            )
    return {
        name: (a[:, :2], a[:, 2], a[:, 3])
        for name, a in ((n, np.array(v)) for n, v in rows.items())
    }


def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return u**3 * (10 - 15 * u + 6 * u**2)


class LaneRun:
    """Call update() at a steady rate. When it returns True, send xy, speed, left and right as the new path."""

    def __init__(
        self,
        lanes,
        order,
        speed_mps,
        pause_s,
        blend_m=5.0,
        accel_mps2=1.0,
        wheelbase_m=0.324,
        understeer=0.05,
        max_steer_rad=0.31,
    ):
        missing = [n for n in order if n not in lanes]
        if missing or not order:
            raise ValueError(
                f"lanes {missing or order} not in the lane file, which has {sorted(lanes)}"
            )
        self.lanes, self.order = lanes, list(order)
        self.speed_mps, self.pause_s, self.blend_m, self.accel = (
            speed_mps,
            pause_s,
            blend_m,
            accel_mps2,
        )
        self.wheelbase, self.understeer, self.max_steer = (
            wheelbase_m,
            understeer,
            max_steer_rad,
        )
        self.state, self.events = WAITING, []
        self.k = -1  # position in order
        self.clockwise = None  # set from the way the car faces at the start
        self.xy = self.speed = self.left = self.right = None
        self.i = 0  # the car's index on the path
        self.done_pts = 0  # points driven since the path started
        self.blend_pts = 0
        self.on_lane = False  # past the blend, on the plain lane
        self.stopped_at = None

    @property
    def lane(self):
        return self.order[self.k] if 0 <= self.k < len(self.order) else ""

    def update(self, t, x, y, yaw, speed, armed, avoiding):
        """armed: dead man held. avoiding: the local planner is steering. True when there is a new path to send."""
        car = np.array([x, y])
        if self.state == WAITING:
            return armed and self._start(car, yaw)
        if self.state == DRIVING:
            self._track(car, yaw)
            # both changes make the controller look for the car again, so wait for a spot where it can't pick wrong
            if (
                avoiding
                or not self.clear[self.i]
                or np.hypot(*(self.xy[self.i] - car)) > 0.25
            ):
                return False
            if not self.on_lane:
                if self.done_pts < self.blend_pts:
                    return False
                self.on_lane = True
                self._use(self.plain, 0.0)
                self._event(f"{self.lane} lane start")
                return True
            if self.done_pts < self.blend_pts + len(self.xy):
                return False
            self._event(f"{self.lane} lane end")
            self.speed = np.zeros(len(self.xy))
            self.state, self.stopped_at = (
                (PAUSED, None) if self.k + 1 < len(self.order) else (DONE, None)
            )
            if self.state == DONE:
                self._event("all lanes done")
            return True
        if self.state == PAUSED:
            if self.stopped_at is None:
                if abs(speed) < 0.05:
                    self.stopped_at = t
            elif t - self.stopped_at >= self.pause_s:
                return self._next(car, yaw)
        return False

    def _event(self, text):
        self.events.append(text)

    def _start(self, car, yaw):
        """Pick the direction from the way the car faces, and take the first lane."""
        p = self.lanes[self.order[0]][0]
        j = int(np.argmin(np.hypot(*(p - car).T)))
        n = normals(p)[j]
        along = (
            np.cos(yaw) * n[1] - np.sin(yaw) * n[0]
        )  # the lane's tangent is (n_y, -n_x)
        if abs(along) < 0.5:
            if not self.events or not self.events[-1].startswith("not started"):
                self._event("not started: the car is pointing across the track")
            return False
        self.clockwise = bool(along < 0)
        return self._next(car, yaw)

    def _next(self, car, yaw):
        self.k += 1
        p, room_in, room_out = self.lanes[self.lane]
        left, right = room_in, room_out  # counter-clockwise: the infield is on the left
        if self.clockwise:
            p, left, right = p[::-1], room_out[::-1], room_in[::-1]
        j = self._nearest(p, car, yaw)
        # The new path carries on at the distance the last one had, so a planner that tracks it isn't thrown
        at = self.i % len(p)
        p, left, right = (np.roll(a, at - j, axis=0) for a in (p, left, right))
        self.plain = (p, left, right)
        self.clear = self._clear_spots(p)
        self.i, self.done_pts, self.on_lane = at, 0, False

        offset = float((car - p[at]) @ normals(p)[at])
        step = np.hypot(*(np.roll(p, -1, 0) - p).T).mean()
        around = (
            np.abs((np.arange(len(p)) - at + len(p) // 2) % len(p) - len(p) // 2) * step
        )
        limit = max(np.abs(curvature(p)).max(), 0.8) * 1.1
        length = self.blend_m
        while True:
            # fades out on both sides of the car, so the loop has no jump behind it
            shift = offset * (1.0 - smoothstep(around / length))
            q = p + normals(p) * shift[:, None]
            if (
                np.abs(curvature(q)).max() <= limit
                or length > 3 * self.blend_m
                or length > len(p) * step / 4
            ):
                break
            length += 1.0
        self.blend_pts = int(np.ceil(length / step))
        self._use((q, left, right), shift)
        self.state = DRIVING
        self._event(
            f"moving to the {self.lane} lane, {'clockwise' if self.clockwise else 'counter-clockwise'}"
        )
        return True

    def _use(self, lane, shift):
        self.xy, left, right = lane
        self.left, self.right = (
            np.maximum(left - shift, 0.25),
            np.maximum(right + shift, 0.25),
        )
        self.speed = self._speeds(self.xy)

    def _speeds(self, p):
        """The set speed, slower where the bend would need more than max_steer, with gentle changes."""
        k = np.maximum(np.abs(curvature(p)), 1e-6)
        bend = np.sqrt(
            np.maximum(self.max_steer / k - self.wheelbase, 0.0) / self.understeer
        )
        v = np.minimum(self.speed_mps, np.maximum(bend, 0.6))
        ds = np.hypot(*(np.roll(p, -1, 0) - p).T).mean()
        for order in (range(2 * len(v)), range(2 * len(v), 0, -1)):
            last = v.min()
            for i in order:
                i %= len(v)
                last = v[i] = min(v[i], np.sqrt(last**2 + 2 * self.accel * ds))
        return v

    @staticmethod
    def _nearest(p, car, yaw):
        """The nearest point where the path goes the car's way (two legs of a lane can be 0.3 m apart)."""
        n = normals(p)
        along = np.cos(yaw) * n[:, 1] - np.sin(yaw) * n[:, 0]
        d = np.hypot(*(p - car).T) + np.where(along > 0.3, 0.0, 1e3)
        return int(np.argmin(d))

    @staticmethod
    def _clear_spots(p, apart_m=2.0):
        n = len(p)
        apart = int(apart_m / np.hypot(*(p[1] - p[0])))
        i = np.arange(n)
        sep = np.abs(i[:, None] - i[None])
        sep = np.minimum(sep, n - sep)
        d = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1])
        return np.where(sep > apart, d, np.inf).min(1) > OTHER_LEG_M

    def _track(self, car, yaw):
        n = len(self.xy)
        near = (self.i + np.arange(-10, WINDOW)) % n
        d = np.hypot(*(self.xy[near] - car).T)
        moved = int(np.argmin(d)) - 10
        if d.min() > LOST_M:  # driven by hand for a bit, or the pose jumped
            moved = (self._nearest(self.xy, car, yaw) - self.i + n // 2) % n - n // 2
        self.i = (self.i + moved) % n
        self.done_pts += moved
