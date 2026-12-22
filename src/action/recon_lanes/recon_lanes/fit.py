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
"""Fit the three reconstruction lanes (inner edge, centre, outer edge) of a track. numpy only, no ROS.

A lane is a closed loop of (x, y) points, counter-clockwise. Each one is pulled onto its line and pushed
off it only where the car could not drive it: too close to a wall on the map, off the track, or a bend
tighter than the car can turn. Solved as a damped least-squares fit whose limits stiffen step by step.
"""

import os

import numpy as np
import yaml
from PIL import Image

from recon_lanes.path import curvature, normals, roll

LANES = ("inner", "center", "outer")
STEP_M = 0.15  # spacing of the exported points, as in the racelines


def length(p):
    return float(np.hypot(*(roll(p, 1) - p).T).sum())


def signed_area(p):
    q = roll(p, 1)
    return 0.5 * float(np.sum(p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]))


def resample(p, step=STEP_M):
    """The closed loop p at even spacing, close to `step`."""
    c = np.vstack([p, p[:1]])
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]
    n = max(8, int(round(s[-1] / step)))
    t = np.arange(n) * s[-1] / n
    return np.column_stack([np.interp(t, s, c[:, 0]), np.interp(t, s, c[:, 1])])


def cut_loops(p, reach=80):
    """Remove the small loops an offset line makes where it folds in on a sharp bend."""
    p, i = p.copy(), 0
    while i < len(p) - 2:
        a, d = p[i], p[i + 1] - p[i]
        b = p[i + 2 : min(i + reach, len(p)) - 1]
        e = p[i + 3 : min(i + reach, len(p))] - b
        den = d[0] * e[:, 1] - d[1] * e[:, 0]
        ok = np.abs(den) > 1e-12
        den = np.where(ok, den, 1.0)
        r = b - a
        t = (r[:, 0] * e[:, 1] - r[:, 1] * e[:, 0]) / den
        u = (r[:, 0] * d[1] - r[:, 1] * d[0]) / den
        hit = np.flatnonzero(ok & (t > 0) & (t < 1) & (u >= 0) & (u < 1))
        if len(hit):
            j = i + 2 + hit[-1]
            p = np.vstack([p[: i + 1], a + t[hit[-1]] * d, p[j + 1 :]])
        i += 1
    return p


def signed_distance(q, poly):
    """Distance of each q to the closed polyline, + on its left, and the gradient (a unit vector)."""
    a = poly
    d = roll(poly, 1) - a
    dd = np.maximum((d * d).sum(1), 1e-12)
    r = q[:, None, :] - a[None]
    t = np.clip((r * d[None]).sum(2) / dd, 0.0, 1.0)
    v = r - t[..., None] * d[None]
    k = np.argmin((v * v).sum(2), axis=1)
    i = np.arange(len(q))
    v, d, r = v[i, k], d[k], r[i, k]
    dist = np.hypot(*v.T)
    n = np.column_stack([-d[:, 1], d[:, 0]]) / np.sqrt(dd[k])[:, None]
    side = np.where((v * n).sum(1) >= 0, 1.0, -1.0)
    far = dist > 1e-6
    grad = np.where(
        far[:, None], side[:, None] * v / np.maximum(dist, 1e-9)[:, None], n
    )
    return side * dist, grad


class Walls:
    """The map's occupied and unknown cells, as points."""

    def __init__(self, map_yaml, around, reach_m=2.0):
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)
        img = np.asarray(
            Image.open(os.path.join(os.path.dirname(map_yaml), meta["image"])).convert(
                "L"
            ),
            float,
        )
        p_occ = img / 255.0 if meta.get("negate", 0) else 1.0 - img / 255.0
        blocked = p_occ >= meta["free_thresh"]
        self.half = meta["resolution"] / 2.0
        # only cells that touch free space can be the nearest one
        free = np.pad(~blocked, 1)
        edge = blocked & (
            free[:-2, 1:-1] | free[2:, 1:-1] | free[1:-1, :-2] | free[1:-1, 2:]
        )
        row, col = np.nonzero(edge)
        xy = np.column_stack([col + 0.5, img.shape[0] - row - 0.5]) * meta[
            "resolution"
        ] + np.array(meta["origin"][:2])
        lo, hi = around.min(0) - reach_m, around.max(0) + reach_m
        self.xy = xy[((xy > lo) & (xy < hi)).all(1)]

    def __call__(self, q):
        """Distance from each q to the nearest wall cell, and the direction away from it."""
        if not len(self.xy):
            return np.full(len(q), np.inf), np.zeros_like(q)
        d = np.empty(len(q))
        g = np.empty_like(q)
        for i in range(0, len(q), 256):
            v = q[i : i + 256, None, :] - self.xy[None]
            sq = (v * v).sum(2)
            k = sq.argmin(1)
            m = np.arange(len(k))
            d[i : i + 256] = np.sqrt(sq[m, k])
            g[i : i + 256] = v[m, k] / np.maximum(d[i : i + 256], 1e-9)[:, None]
        return d - self.half, g


def track_edges(raceline_csv):
    """(inner, outer, raceline), all counter-clockwise, from a track's x_m,y_m,v_mps,dr_m,dl_m file."""
    t = np.loadtxt(raceline_csv, delimiter=",", skiprows=1)
    p, right, left = t[:, :2], t[:, 3], t[:, 4]
    if np.hypot(*(p[0] - p[-1])) < 1e-3:
        p, right, left = p[:-1], right[:-1], left[:-1]
    if signed_area(p) < 0:
        p, right, left = p[::-1], left[::-1], right[::-1]
    n = normals(p)
    return _clean_edge(p + n * left[:, None]), _clean_edge(p - n * right[:, None]), p


def _clean_edge(e, average_m=0.5):
    """An edge without fold loops (also across its first point), and without the raceline's sampling noise."""
    e = cut_loops(e)
    e = resample(cut_loops(np.roll(e, len(e) // 2, axis=0)), 0.1)
    k = int(average_m / 0.2)
    return sum(np.roll(e, i, axis=0) for i in range(-k, k + 1)) / (2 * k + 1)


def smooth_resample(p, step):
    """Even spacing through a periodic cubic spline, so the curvature stays smooth on a finer mesh."""
    c = resample(p, length(p) / len(p))
    n, h = len(c), length(c) / len(c)
    eye = np.eye(n)
    m = np.linalg.solve(
        4 * eye + np.roll(eye, 1, 0) + np.roll(eye, -1, 0),
        6 * (roll(c, 1) - 2 * c + roll(c, -1)) / h**2,
    )
    count = max(8, int(round(n * h / step)))
    t = np.arange(count) * n / count
    k = t.astype(int)
    u, v = (t - k)[:, None], (k + 1) % n
    w = 1 - u
    return w * c[k] + u * c[v] + h**2 / 6 * ((w**3 - w) * m[k] + (u**3 - u) * m[v])


def fit_lane(
    name, inner, outer, start, walls, min_radius_m, wall_clearance_m, inset_m=0.0
):
    """One lane, counter-clockwise, near STEP_M spacing, from a drivable start line (the raceline).

    inset_m keeps the edge lanes that far off their edge.
    """
    p = resample(start, 2 * STEP_M)
    limits = (walls, 1.0 / min_radius_m, wall_clearance_m, inset_m)
    #                      mesh, stiffness of the limits, most steps
    for step_m, hard, most in (
        (2 * STEP_M, 10.0, 40),
        (2 * STEP_M, 100.0, 60),
        (STEP_M, 100.0, 30),
    ):
        p = smooth_resample(p, step_m)
        terms = _residuals(p, name, inner, outer, *limits)
        damping = 1e-4
        for _ in range(most):
            step = _step(*terms, hard, damping, len(p))
            step *= min(1.0, 0.3 / max(np.hypot(*step.T).max(), 1e-9))
            cost = _cost(*terms, hard)
            for shrink in (1.0, 0.5, 0.2, 0.05):
                new = _residuals(p + shrink * step, name, inner, outer, *limits)
                if _cost(*new, hard) < cost:
                    break
            else:
                damping *= 30
                if damping > 100:
                    break
                continue
            p, terms, damping = p + shrink * step, new, max(damping / 5, 1e-6)
            if cost - _cost(*new, hard) < 2e-4 * cost:
                break
    return p


def _cost(soft, limits, hard):
    return sum(float(r @ r) for r, _ in soft) + hard**2 * sum(
        float(np.sum(np.maximum(v, 0) ** 2)) for v, _ in limits
    )


def _add(A, b, r, terms, weight, n):
    """Add the residuals r (one per point) to the normal equations; each term is (point offset, d r / d point)."""
    i = np.arange(n)
    flat = [(2 * ((i + k) % n) + axis, g[:, axis]) for k, g in terms for axis in (0, 1)]
    for c, g in flat:
        b += np.bincount(c, weight * g * r, 2 * n)
    for c1, g1 in flat:
        for c2, g2 in flat:
            A[2 * n * c1 + c2] += (
                weight * g1 * g2
            )  # c1 is unique over the points, so no index repeats


def _step(soft, limits, hard, damping, n):
    """The step of the linearised fit. Which limits it touches is found by solving it again until they settle."""
    A0, b0 = np.zeros(4 * n * n), np.zeros(2 * n)
    for r, terms in soft:
        _add(A0, b0, r, terms, 1.0, n)
    A0[:: 2 * n + 1] += damping
    step, active = np.zeros((n, 2)), None
    for _ in range(12):
        ahead = [
            v + sum((np.roll(step, -k, 0) * g).sum(1) for k, g in terms)
            for v, terms in limits
        ]
        now = [v > 0 for v in ahead]
        if active is not None and all((x == y).all() for x, y in zip(now, active)):
            break
        active = now
        A, b = A0.copy(), b0.copy()
        for (v, terms), on in zip(limits, active):
            _add(A, b, v, terms, hard**2 * on, n)
        step = np.linalg.solve(A.reshape(2 * n, 2 * n), -b).reshape(-1, 2)
    return step


def _residuals(p, name, inner, outer, walls, k_max, clearance, inset):
    """(soft, limits) at p: lists of (value per point, derivative terms). Soft ones go to 0, limits stay <= 0."""
    n = len(p)
    d_in, g_in = signed_distance(p, inner)  # edges run counter-clockwise: + = infield
    d_out, g_out = signed_distance(p, outer)  # + = track side
    if name == "center":
        soft = [((d_in + d_out) / 2, [(0, (g_in + g_out) / 2)])]
    elif name == "inner":
        soft = [(d_in + inset, [(0, g_in)])]
    else:
        soft = [(d_out - inset, [(0, g_out)])]
    d_wall, g_wall = walls(p)
    limits = [
        (d_in, [(0, g_in)]),
        (-d_out, [(0, -g_out)]),
        (np.maximum(clearance - d_wall, -9.0), [(0, -g_wall)]),
    ]

    # curvature = turning angle over the mean of the two segments, so stretching the spacing can't hide it
    a, b = p - roll(p, -1), roll(p, 1) - p
    len_a, len_b = np.hypot(*a.T)[:, None], np.hypot(*b.T)[:, None]
    h = length(p) / n
    kappa = curvature(p)[:, None]
    s = np.sign(kappa) / (len_a + len_b)
    dk_da = s * (
        2 * np.column_stack([a[:, 1], -a[:, 0]]) / len_a**2 - kappa * a / len_a
    )
    dk_db = s * (
        2 * np.column_stack([-b[:, 1], b[:, 0]]) / len_b**2 - kappa * b / len_b
    )
    # a little inside the limit, so the fitted line ends up within it
    w = 0.3
    turn = [(-1, -w * dk_da), (0, w * (dk_da - dk_db)), (1, w * dk_db)]
    limits.append((w * (np.abs(kappa[:, 0]) - 0.98 * k_max), turn))

    # even spacing, and no sudden change of curvature
    e = b / len_b
    soft.append((3.0 * (len_b[:, 0] - h), [(0, -3.0 * e), (1, 3.0 * e)]))
    w = 0.05 / h**3
    third = roll(p, 2) - 3 * roll(p, 1) + 3 * p - roll(p, -1)
    for axis in (0, 1):
        u = np.zeros((n, 2))
        u[:, axis] = w
        soft.append((w * third[:, axis], [(2, u), (1, -3 * u), (0, 3 * u), (-1, -u)]))
    return soft, limits
