#!/usr/bin/env python3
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
"""Make a track's reconstruction lanes: race_tracks/tracks/<track>/recon_lanes.csv (needs numpy, pillow, pyyaml).

    python3 src/action/recon_lanes/make_lanes.py pse_fifth_floor_variation_1 --preview /tmp/lanes.png

The edges are the ones laid out for the raceline (dr_m, dl_m in raceline.csv); the walls come from map.pgm.
A lane sits on its edge wherever the map allows it, so nothing has to say whether the track is open or walled.
"""

import os

# Three lanes are solved side by side; without this each would also start a thread per core
os.environ.setdefault("OPENBLAS_NUM_THREADS", "2")
os.environ.setdefault("OMP_NUM_THREADS", "2")

import argparse  # noqa: E402
import sys  # noqa: E402
from concurrent.futures import ProcessPoolExecutor  # noqa: E402

import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from recon_lanes import fit  # noqa: E402

TRACKS = os.path.join(HERE, "..", "..", "world_modeling", "race_tracks", "tracks")
WIDTH_SLACK_M = 0.25  # half the car plus 0.1 m: a car centred on an edge still counts as on the track


def report(name, p, inner, outer, walls, args):
    """Print how close the lane is to its line; True if the car can drive it."""
    d_in, d_out = fit.signed_distance(p, inner)[0], fit.signed_distance(p, outer)[0]
    want = {
        "inner": d_in + args.inset,
        "outer": d_out - args.inset,
        "center": (d_in + d_out) / 2,
    }[name]
    radius, wall = 1 / np.abs(fit.curvature(p)).max(), walls(p)[0].min()
    past = max(d_in.max(), -d_out.min())
    ok = (
        radius > 0.95 * args.min_radius
        and wall > args.wall_clearance - 0.03
        and past < 0.05
    )
    print(
        f"{name:7s} {fit.length(p):6.1f} m  on its line {100 * np.mean(np.abs(want) < 0.05):3.0f} %  "
        f"farthest off {np.abs(want).max():.2f} m  tightest bend {radius:.2f} m  nearest wall {wall:.2f} m"
        f"{'' if ok else '  <- NOT DRIVABLE'}"
    )
    return ok


def preview(path, lanes, inner, outer, walls, px=40):
    lo, hi = outer.min(0) - 1.5, outer.max(0) + 1.5
    img = Image.new("RGB", tuple(((hi - lo) * px).astype(int)), "white")
    draw = ImageDraw.Draw(img)

    def to_px(p):
        return [
            (float(x), float(y))
            for x, y in np.column_stack([p[:, 0] - lo[0], hi[1] - p[:, 1]]) * px
        ]

    for x, y in to_px(walls.xy):
        draw.rectangle((x - 1, y - 1, x + 1, y + 1), fill="black")
    for p, color in ((inner, "orange"), (outer, "orange")):
        draw.line(to_px(np.vstack([p, p[:1]])), fill=color, width=2)
    for p, color in zip((lanes[n] for n in fit.LANES), ("blue", "green", "red")):
        draw.line(to_px(np.vstack([p, p[:1]])), fill=color, width=3)
    img.save(path)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("track", help="folder in race_tracks/tracks, or a path to one")
    ap.add_argument(
        "--min-radius",
        type=float,
        default=1.25,
        help="m, tightest bend (full lock at 1 m/s is about 1.06)",
    )
    ap.add_argument(
        "--wall-clearance",
        type=float,
        default=0.35,
        help="m, car centre to a wall (half the car is 0.14)",
    )
    ap.add_argument(
        "--inset",
        type=float,
        default=0.0,
        help="m, keep the edge lanes this far inside the edges",
    )
    ap.add_argument(
        "--preview",
        help="also draw the lanes to this PNG: inner blue, centre green, outer red",
    )
    args = ap.parse_args()

    folder = (
        args.track if os.path.isdir(args.track) else os.path.join(TRACKS, args.track)
    )
    inner, outer, race = fit.track_edges(os.path.join(folder, "raceline.csv"))
    walls = fit.Walls(os.path.join(folder, "map.yaml"), outer)
    with ProcessPoolExecutor(3) as pool:
        jobs = [
            pool.submit(
                fit.fit_lane,
                n,
                inner,
                outer,
                race,
                walls,
                args.min_radius,
                args.wall_clearance,
                args.inset,
            )
            for n in fit.LANES
        ]
        lanes = {n: job.result() for n, job in zip(fit.LANES, jobs)}

    drivable = [report(n, lanes[n], inner, outer, walls, args) for n in fit.LANES]
    if args.preview:
        preview(args.preview, lanes, inner, outer, walls)
    if not all(drivable):
        sys.exit(
            "Not written: try a smaller --min-radius or --wall-clearance, or a larger --inset"
        )

    out = os.path.normpath(os.path.join(folder, "recon_lanes.csv"))
    with open(out, "w") as f:
        f.write(
            "lane,x_m,y_m,inner_m,outer_m\n"
        )  # inner_m, outer_m: room to that side of the track
        for name, p in lanes.items():
            to_in = np.abs(fit.signed_distance(p, inner)[0]) + WIDTH_SLACK_M
            to_out = np.abs(fit.signed_distance(p, outer)[0]) + WIDTH_SLACK_M
            for (x, y), i, o in zip(p, to_in, to_out):
                f.write(f"{name},{x:.4f},{y:.4f},{i:.3f},{o:.3f}\n")
    print("Wrote", out)


if __name__ == "__main__":
    main()
