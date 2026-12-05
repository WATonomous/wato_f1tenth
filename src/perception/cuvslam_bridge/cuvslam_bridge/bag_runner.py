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
"""Run cuVSLAM offline on a bag, frame by frame, and report speed and trajectories.

    ros2 run cuvslam_bridge cuvslam_bag <bag> [--out DIR] [--params YAML] [--save-map]

Every stereo pair in the bag is tracked (nothing is dropped, so this is not a real-time test:
the per-frame time it reports says whether the Jetson would keep up live). Writes to --out:

  vo.tum           visual odometry, base_link in the frame base_link had at the first frame
  slam.tum         SLAM poses after the last loop closure (smooth, same frame as vo.tum)
  slam_live.tum    SLAM poses as they came out of each track() call (what a live node publishes)
  ref_<topic>.tum  the bag's own odometry topics (--reference), in their own frames
  summary.yaml     frames, tracking losses, per-frame time, path lengths, settings used
  map/             the cuVSLAM map, with --save-map (for localization later)

TUM format: "t x y z qx qy qz qw" per line, t in seconds; compare with evo
(e.g. `evo_ape tum ref_hal_odom.tum slam.tum -a`).
"""

import argparse
import os
import sys
import threading
import time

import numpy as np
import yaml

from cuvslam_bridge import geometry, images, rig

DEFAULT_REFERENCES = ["/hal/odom", "/hal/localization/odom"]
TF_STATIC = "/tf_static"
# Unpaired left/right frames older than this behind the newest one are dropped
PAIR_WINDOW_NS = 200_000_000


def default_params_path():
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory("perception_bringup"),
        "config",
        "car",
        "cuvslam.yaml",
    )


def tum_line(stamp_ns, transform):
    q, t = geometry.split_transform(transform)
    return (
        f"{stamp_ns * 1e-9:.9f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} "
        f"{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n"
    )


def write_tum(path, rows):
    with open(path, "w") as f:
        for stamp_ns, transform in rows:
            f.write(tum_line(stamp_ns, transform))


def path_length(rows):
    if len(rows) < 2:
        return 0.0
    xyz = np.array([m[:3, 3] for _, m in rows])
    return float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum())


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


pose_to_transform = rig.pose_to_transform


def odom_to_transform(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return geometry.make_transform((q.x, q.y, q.z, q.w), (p.x, p.y, p.z))


def percentile_ms(values, pct):
    return round(float(np.percentile(values, pct)) * 1e3, 2) if values else None


def open_reader(bag, topics):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=""),
        rosbag2_py.ConverterOptions(
            input_serialization_format="", output_serialization_format=""
        ),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in types]
    reader.set_filter(
        rosbag2_py.StorageFilter(topics=[t for t in topics if t in types])
    )
    return reader, types, missing


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag", help="bag directory (or .mcap file)")
    ap.add_argument("--out", help="output directory (default: ./cuvslam_<bag name>)")
    ap.add_argument(
        "--params", help="parameter YAML (default: perception_bringup car/cuvslam.yaml)"
    )
    ap.add_argument(
        "--start", type=float, default=0.0, help="skip the first S seconds of images"
    )
    ap.add_argument(
        "--duration", type=float, default=0.0, help="stop after S seconds (0 = all)"
    )
    ap.add_argument(
        "--frame-step", type=int, default=1, help="track every Nth pair (2 = 30 Hz)"
    )
    ap.add_argument(
        "--save-map", action="store_true", help="save the cuVSLAM map to <out>/map"
    )
    ap.add_argument(
        "--reference",
        nargs="*",
        default=DEFAULT_REFERENCES,
        help="nav_msgs/Odometry topics written out for comparison",
    )
    return ap.parse_args(argv)


def main(argv=None):  # noqa: C901 (one linear pass over the bag)
    args = parse_args(sys.argv[1:] if argv is None else argv)
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    import cuvslam

    params_path = args.params or default_params_path()
    params = rig.load_params(params_path)
    bag = args.bag.rstrip("/")
    out = os.path.abspath(args.out or f"cuvslam_{os.path.basename(bag)}")
    os.makedirs(out, exist_ok=True)

    transport = params.get("bag_image_transport", "zstd")
    left_topic = rig.image_topic(params["left_image_topic"], transport)
    right_topic = rig.image_topic(params["right_image_topic"], transport)
    left_info_topic, right_info_topic = (
        params["left_info_topic"],
        params["right_info_topic"],
    )
    base_frame = params.get("base_frame", "base_link")
    optical_frame = params.get("left_optical_frame", "camera_infra1_optical_frame")
    topics = [left_topic, right_topic, left_info_topic, right_info_topic, TF_STATIC]
    topics += args.reference
    reader, types, missing = open_reader(bag, topics)
    for name in (left_topic, right_topic, left_info_topic, right_info_topic):
        if name in missing:
            sys.exit(f"{bag} has no {name}; set the topic in {params_path}")
    for name in missing:
        print(f"note: {bag} has no {name}")
    msg_types = {name: get_message(types[name]) for name in topics if name in types}

    print(
        f"cuVSLAM {cuvslam.get_version()} | bag {bag} | params {params_path} | out {out}"
    )
    cuvslam.warm_up_gpu()

    tf_tree = geometry.StaticTfTree()
    infos = {}
    tracker = None
    base_t_rig = None
    rig_t_base = None
    pending = {}  # stamp -> {"l": msg, "r": msg}
    first_stamp = None
    last_tracked = None
    pair_index = 0
    track_s = []
    lost = 0
    vo_rows, slam_live_rows = [], []
    refs = {name: [] for name in args.reference if name in types}
    stats = {"pairs_seen": 0, "unpaired_dropped": 0, "out_of_order": 0}
    wall_start = time.monotonic()

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, msg_types[topic])

        if topic == TF_STATIC:
            tf_tree.add_tf_message(msg)
            continue
        if topic in refs:
            refs[topic].append((stamp_ns(msg.header), odom_to_transform(msg)))
            continue
        if topic == left_info_topic:
            infos.setdefault("l", msg)
            continue
        if topic == right_info_topic:
            infos.setdefault("r", msg)
            continue

        # an image
        stamp = stamp_ns(msg.header)
        side = "l" if topic == left_topic else "r"
        pending.setdefault(stamp, {})[side] = msg
        newest = stamp
        for old in [s for s in pending if s < newest - PAIR_WINDOW_NS]:
            del pending[old]
            stats["unpaired_dropped"] += 1
        if len(pending.get(stamp, {})) < 2:
            continue
        pair = pending.pop(stamp)
        stats["pairs_seen"] += 1

        if first_stamp is None:
            first_stamp = stamp
        t_rel = (stamp - first_stamp) * 1e-9
        if t_rel < args.start:
            continue
        if args.duration > 0 and t_rel > args.start + args.duration:
            break
        pair_index += 1
        if (pair_index - 1) % args.frame_step:
            continue
        if last_tracked is not None and stamp <= last_tracked:
            stats["out_of_order"] += 1
            continue

        if tracker is None:
            if "l" not in infos or "r" not in infos:
                continue  # no camera_info yet
            left, right, baseline = rig.stereo_from_infos(
                infos["l"], infos["r"], params.get("right_cx_offset_px", 0.0)
            )
            try:
                base_t_rig = tf_tree.lookup(base_frame, optical_frame)
            except LookupError as e:
                sys.exit(
                    f"{e}: the bag needs /tf_static from {base_frame} to {optical_frame}"
                )
            rig_t_base = geometry.invert(base_t_rig)
            tracker = rig.make_tracker(cuvslam, left, right, baseline, params)
            print(
                f"rig: {left.width}x{left.height}, fx {left.fx:.2f}, baseline {baseline * 1e3:.2f} mm, "
                f"right cx offset {params.get('right_cx_offset_px', 0.0)} px; "
                f"{base_frame} -> {optical_frame} xyz {np.round(base_t_rig[:3, 3], 3).tolist()}"
            )

        frame = (images.to_array(pair["l"]), images.to_array(pair["r"]))
        t0 = time.perf_counter()
        estimate, slam_pose = tracker.track(stamp, frame)
        track_s.append(time.perf_counter() - t0)
        last_tracked = stamp

        world_from_rig = estimate.world_from_rig
        if world_from_rig is None:
            lost += 1
            continue
        # base_link pose in the frame base_link had when cuVSLAM started (ROS axes)
        vo_rows.append(
            (stamp, base_t_rig @ pose_to_transform(world_from_rig.pose) @ rig_t_base)
        )
        if slam_pose is not None:
            slam_live_rows.append(
                (stamp, base_t_rig @ pose_to_transform(slam_pose) @ rig_t_base)
            )

        if len(track_s) % 600 == 0:
            print(
                f"  {t_rel:7.1f} s  {len(track_s)} frames  "
                f"{1.0 / np.mean(track_s[-600:]):6.1f} fps (last 600)  lost {lost}"
            )

    if tracker is None:
        sys.exit("no stereo pair was tracked (missing camera_info or images?)")
    wall_s = time.monotonic() - wall_start

    slam_rows = [
        (p.timestamp_ns, base_t_rig @ pose_to_transform(p.pose) @ rig_t_base)
        for p in tracker.get_all_slam_poses()
    ]

    map_saved = None
    if args.save_map:
        done = threading.Event()
        result = {}

        def on_saved(ok):
            result["ok"] = bool(ok)
            done.set()

        tracker.save_map(os.path.join(out, "map"), on_saved)
        map_saved = result.get("ok") if done.wait(300) else False

    write_tum(os.path.join(out, "vo.tum"), vo_rows)
    write_tum(os.path.join(out, "slam.tum"), slam_rows)
    write_tum(os.path.join(out, "slam_live.tum"), slam_live_rows)
    for name, rows in refs.items():
        write_tum(os.path.join(out, "ref" + name.replace("/", "_") + ".tum"), rows)

    image_span_s = (last_tracked - vo_rows[0][0]) * 1e-9 if vo_rows else 0.0
    summary = {
        "bag": os.path.abspath(bag),
        "params_file": params_path,
        "params": params,
        "cuvslam_version": str(cuvslam.get_version()),
        "frame_step": args.frame_step,
        "frames_tracked": len(track_s),
        "frames_lost": lost,
        "pairs_seen": stats["pairs_seen"],
        "unpaired_dropped": stats["unpaired_dropped"],
        "out_of_order_skipped": stats["out_of_order"],
        "camera_seconds": round(image_span_s, 2),
        "camera_fps": round(len(track_s) / image_span_s, 2) if image_span_s else None,
        "track_ms": {
            "mean": round(float(np.mean(track_s)) * 1e3, 2),
            "p50": percentile_ms(track_s, 50),
            "p95": percentile_ms(track_s, 95),
            "p99": percentile_ms(track_s, 99),
            "max": percentile_ms(track_s, 100),
        },
        "track_fps": round(1.0 / float(np.mean(track_s)), 1),
        "wall_seconds": round(wall_s, 1),
        "path_m": {
            "vo": round(path_length(vo_rows), 2),
            "slam": round(path_length(slam_rows), 2),
        },
        "slam_poses": len(slam_rows),
        "map_saved": map_saved,
    }
    with open(os.path.join(out, "summary.yaml"), "w") as f:
        yaml.safe_dump(summary, f, sort_keys=False)

    keeps_up = summary["camera_fps"] and summary["track_fps"] >= summary["camera_fps"]
    print(
        f"\n{summary['frames_tracked']} frames, {lost} lost | track {summary['track_ms']['mean']} ms "
        f"mean, {summary['track_ms']['p95']} ms p95 = {summary['track_fps']} fps vs camera "
        f"{summary['camera_fps']} fps ({'keeps up' if keeps_up else 'TOO SLOW for live'}) | "
        f"path vo {summary['path_m']['vo']} m, slam {summary['path_m']['slam']} m"
    )
    if map_saved is not None:
        print(f"map saved: {map_saved}")
    print(f"results in {out}")


if __name__ == "__main__":
    main()
