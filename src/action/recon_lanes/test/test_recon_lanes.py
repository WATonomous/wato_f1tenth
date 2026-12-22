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
"""The lane fit and the lane sequence, on a small made-up track (no ROS graph needed)."""

import math

import numpy as np
import pytest

from recon_lanes import fit
from recon_lanes.path import curvature, normals
from recon_lanes.run import DONE, LaneRun


def stadium(radius, straight=8.0):
    """Counter-clockwise loop: two straights joined by half circles."""
    a = np.linspace(-np.pi / 2, np.pi / 2, 60)
    right = np.column_stack([straight / 2 + radius * np.cos(a), radius * np.sin(a)])
    return fit.resample(np.vstack([right, -right]), 0.1)


INNER, CENTER, OUTER = stadium(1.6), stadium(2.3), stadium(3.0)


def no_walls(q):
    return np.full(len(q), np.inf), np.zeros_like(q)


def post(q):
    """One wall point on the outer edge, in the middle of the bottom straight."""
    v = q - np.array([0.0, -3.0])
    d = np.maximum(np.hypot(*v.T), 1e-9)
    return d, v / d[:, None]


@pytest.mark.parametrize(
    "name,edge", [("inner", INNER), ("center", CENTER), ("outer", OUTER)]
)
def test_open_track_lane_is_on_its_line(name, edge):
    lane = fit.fit_lane(name, INNER, OUTER, CENTER, no_walls, 1.25, 0.35)
    assert np.abs(fit.signed_distance(lane, edge)[0]).max() < 0.05
    assert fit.signed_area(lane) > 0


def test_wall_pushes_the_lane_in_only_where_it_is():
    lane = fit.fit_lane("outer", INNER, OUTER, CENTER, post, 1.25, 0.35)
    off = np.abs(fit.signed_distance(lane, OUTER)[0])
    assert post(lane)[0].min() > 0.32
    assert off[lane[:, 1] > 0].max() < 0.05
    assert 1 / np.abs(curvature(lane)).max() > 1.2


def drive(speed, clockwise, avoiding=lambda t: False, facing=0.0):
    """Drive a point that follows the path exactly at the asked speed. Returns the run and its events' times."""
    lanes = {}
    for name, line in (("inner", INNER), ("center", CENTER), ("outer", OUTER)):
        p = fit.resample(line)
        room = [np.abs(fit.signed_distance(p, e)[0]) + 0.25 for e in (INNER, OUTER)]
        lanes[name] = (p, *room)
    run = LaneRun(lanes, ["inner", "center", "outer"], speed, 5.0)
    p = lanes["center"][0][::-1] if clockwise else lanes["center"][0]
    n = normals(p)[0]
    car, yaw = p[0].copy(), math.atan2(-n[0], n[1]) + facing
    times, t, v, jumps = [], 0.0, 0.0, []
    while run.state != DONE and t < 300:
        before = None if run.xy is None else run.xy[run.i].copy()
        if run.update(t, *car, yaw, v, True, avoiding(t)) and before is not None:
            jumps.append(np.hypot(*(run.xy[run.i] - before)))
        times += [(t, e) for e in run.events[len(times) :]]
        if run.xy is not None:
            v = run.speed[run.i]
            ahead = run.xy[(run.i + 2) % len(run.xy)] - car
            yaw = math.atan2(ahead[1], ahead[0])
            car = car + v * 0.05 * ahead / np.hypot(*ahead)
        t += 0.05
    return run, times, jumps


@pytest.mark.parametrize("clockwise", [False, True])
def test_drives_the_three_lanes_with_pauses(clockwise):
    run, times, jumps = drive(1.0, clockwise)
    assert run.state == DONE and run.clockwise == clockwise
    assert max(jumps) < 0.2  # a new path never moves away from under the car
    at = {e: t for t, e in times}
    for name, line in (("inner", INNER), ("center", CENTER), ("outer", OUTER)):
        lap = at[f"{name} lane end"] - at[f"{name} lane start"]
        assert lap == pytest.approx(fit.length(line), abs=2.0)  # a whole lap at 1 m/s
    way = "clockwise" if clockwise else "counter-clockwise"
    assert at[f"moving to the center lane, {way}"] - at["inner lane end"] >= 5.0


def test_does_not_pause_while_avoiding_something():
    _, times, _ = drive(1.0, False, avoiding=lambda t: 25 < t < 60)
    assert {e: t for t, e in times}["inner lane end"] >= 60


def test_waits_when_facing_across_the_track():
    run = LaneRun(
        {"inner": (fit.resample(INNER), np.ones(200), np.ones(200))},
        ["inner"],
        1.0,
        5.0,
    )
    assert not run.update(0.0, 0.0, -1.6, math.pi / 2, 0.0, True, False)
    assert run.events == ["not started: the car is pointing across the track"]


def test_unknown_lane_is_an_error():
    with pytest.raises(ValueError):
        LaneRun({}, ["inner"], 1.0, 5.0)
