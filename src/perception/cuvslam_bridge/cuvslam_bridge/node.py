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
"""Live cuVSLAM on the RealSense infrared pair.

Subscribes the left/right infrared images (exact-time pairs) and their camera_info, tracks every
pair, and publishes:

  odometry_topic      nav_msgs/Odometry, visual odometry of base_link in odom_frame (smooth)
  localization_topic  nav_msgs/Odometry, SLAM pose of base_link in map_frame (jumps at loop
                      closures); in localization mode only once localized in the loaded map
  status_topic        diagnostic_msgs/DiagnosticArray at 1 Hz: state, rates, per-frame time,
                      dropped frames, latency (the numbers to record while driving)

Modes: `localization` loads map_dir and localizes near initial_x/y/yaw (keep the car still until
the state is LOCALIZED); `slam` builds a map from scratch, saved with the ~/save_map service.
No TF is published.
"""

import collections
import math
import threading
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from cuvslam_bridge import geometry, images, rig

WAITING = "WAITING_FOR_CAMERA"  # no camera_info / TF yet
LOCALIZING = "LOCALIZING"
LOCALIZED = "LOCALIZED"
MAPPING = "MAPPING"
LOST = "LOST"  # visual odometry failed on the last frame

# Declared parameters and their neutral defaults (real values: perception_bringup car/cuvslam.yaml)
PARAMS = {
    "left_image_topic": "/camera/camera/infra1/image_rect_raw",
    "right_image_topic": "/camera/camera/infra2/image_rect_raw",
    "image_transport": "raw",
    "left_info_topic": "/camera/camera/infra1/camera_info",
    "right_info_topic": "/camera/camera/infra2/camera_info",
    "base_frame": "base_link",
    "left_optical_frame": "camera_infra1_optical_frame",
    "right_cx_offset_px": 0.0,
    "mode": "localization",
    "map_dir": "",
    "map_frame": "map",
    "odom_frame": "cuvslam_odom",
    "localization_topic": "/cuvslam/localization/odom",
    "odometry_topic": "/cuvslam/odom",
    "status_topic": "/cuvslam/status",
    "initial_x": 0.0,
    "initial_y": 0.0,
    "initial_yaw": 0.0,
    "localization.horizontal_search_radius": 2.0,
    "localization.horizontal_step": 0.25,
    "localization.vertical_search_radius": 0.2,
    "localization.vertical_step": 0.1,
    "localization.angular_step_rads": 0.05,
    "relocalize_retry_s": 2.0,
    # cuVSLAM library defaults
    "odometry.odometry_mode": "multicamera",
    "odometry.multicam_mode": "precision",
    "odometry.rectified_stereo_camera": True,
    "odometry.use_motion_model": True,
    "odometry.use_denoising": False,
    "slam.planar_constraints": False,
    "slam.max_map_size": 300,
    "slam.max_landmarks_distance": 100.0,
    "slam.throttling_time_ms": 0,
    "slam.sync_mode": False,
}
# Once localization reports success, the SLAM pose must agree with it (moved on by odometry)
# within this distance before it is published: cuVSLAM applies the result a few frames later
SETTLE_TOLERANCE_M = 0.3
SETTLE_TIMEOUT_S = 3.0
STATUS_PERIOD_S = 1.0
LOG_PERIOD_S = 10.0


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def odometry_msg(stamp, frame, child, transform):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.child_frame_id = child
    q, t = geometry.split_transform(transform)
    p = msg.pose.pose
    p.position.x, p.position.y, p.position.z = (float(v) for v in t)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (
        float(v) for v in q
    )
    return msg


class Window:
    """Counts and per-frame times since the last status message."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.start = time.monotonic()
        self.pairs = 0
        self.tracked = 0
        self.dropped = 0
        self.lost = 0
        self.track_s = []
        self.latency_s = []


class CuvslamNode(Node):
    def __init__(self):
        super().__init__("cuvslam_node")
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)
        p = {name: self.get_parameter(name).value for name in PARAMS}
        self.p = p
        if p["mode"] not in ("localization", "slam"):
            raise ValueError(f"mode must be localization or slam, not {p['mode']!r}")
        if p["mode"] == "localization" and not p["map_dir"]:
            raise ValueError("mode localization needs map_dir (a folder with data.mdb)")

        import cuvslam

        self.cuvslam = cuvslam
        cuvslam.warm_up_gpu()

        self.tracker = None
        self.frames = None  # rig.RigToBase
        self.infos = {}
        self.state = WAITING
        self.lock = (
            threading.Lock()
        )  # localization callbacks come from cuVSLAM's thread
        self.loc = {}  # current localization attempt
        self.loc_attempts = 0
        self.loc_started = None
        self.localized_after_s = None
        self.vo_history = collections.deque(maxlen=900)  # (stamp, world_T_rig VO)
        self.last_stamp = None
        self.frame_period_ns = None
        self.window = Window()
        self.total = Window()
        self.last_log = time.monotonic()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        image_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        transport = p["image_transport"]
        image_type = Image if transport in ("", "raw") else CompressedImage
        left = Subscriber(
            self,
            image_type,
            rig.image_topic(p["left_image_topic"], transport),
            qos_profile=image_qos,
        )
        right = Subscriber(
            self,
            image_type,
            rig.image_topic(p["right_image_topic"], transport),
            qos_profile=image_qos,
        )
        self.sync = TimeSynchronizer([left, right], 6)
        self.sync.registerCallback(self.on_pair)
        info_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for side, topic in (("l", p["left_info_topic"]), ("r", p["right_info_topic"])):
            self.create_subscription(
                CameraInfo,
                topic,
                lambda msg, side=side: self.infos.setdefault(side, msg),
                info_qos,
            )

        self.loc_pub = self.create_publisher(Odometry, p["localization_topic"], 10)
        self.odom_pub = self.create_publisher(Odometry, p["odometry_topic"], 10)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status_pub = self.create_publisher(
            DiagnosticArray, p["status_topic"], status_qos
        )
        self.create_timer(STATUS_PERIOD_S, self.publish_status)
        self.create_service(Trigger, "~/save_map", self.on_save_map)
        self.get_logger().info(
            f"cuVSLAM {cuvslam.get_version()}, mode {p['mode']}"
            + (f", map {p['map_dir']}" if p["mode"] == "localization" else "")
        )

    # --- setup ----------------------------------------------------------------

    def try_init(self):
        """Create the tracker once both camera_infos and the camera TF are known."""
        if "l" not in self.infos or "r" not in self.infos:
            return False
        p = self.p
        try:
            tf = self.tf_buffer.lookup_transform(
                p["base_frame"], p["left_optical_frame"], Time()
            )
        except TransformException:
            return False
        r, t = tf.transform.rotation, tf.transform.translation
        base_t_rig = geometry.make_transform((r.x, r.y, r.z, r.w), (t.x, t.y, t.z))
        left, right, baseline = rig.stereo_from_infos(
            self.infos["l"], self.infos["r"], p["right_cx_offset_px"]
        )
        params = {
            "odometry": {
                k.split(".", 1)[1]: v for k, v in p.items() if k.startswith("odometry.")
            },
            "slam": {
                k.split(".", 1)[1]: v for k, v in p.items() if k.startswith("slam.")
            },
        }
        self.tracker = rig.make_tracker(self.cuvslam, left, right, baseline, params)
        self.frames = rig.RigToBase(base_t_rig)
        self.state = LOCALIZING if p["mode"] == "localization" else MAPPING
        self.get_logger().info(
            f"tracker ready: {left.width}x{left.height}, fx {left.fx:.2f}, "
            f"baseline {baseline * 1e3:.2f} mm, right cx offset {p['right_cx_offset_px']} px"
        )
        return True

    # --- localization -----------------------------------------------------------

    def start_localization(self, stamp, frame):
        p = self.p
        guess_map_t_base = geometry.make_transform(
            (0.0, 0.0, math.sin(p["initial_yaw"] / 2), math.cos(p["initial_yaw"] / 2)),
            (p["initial_x"], p["initial_y"], 0.0),
        )
        guess = rig.transform_to_pose(
            self.cuvslam, self.frames.to_rig(guess_map_t_base)
        )
        settings = self.cuvslam.Tracker.SlamLocalizationSettings(
            horizontal_search_radius=p["localization.horizontal_search_radius"],
            vertical_search_radius=p["localization.vertical_search_radius"],
            horizontal_step=p["localization.horizontal_step"],
            vertical_step=p["localization.vertical_step"],
            angular_step_rads=p["localization.angular_step_rads"],
        )
        attempt = {"stamp": stamp, "result": None, "done": False, "ok_at": None}
        with self.lock:
            self.loc = attempt
        self.loc_attempts += 1
        if self.loc_started is None:
            self.loc_started = time.monotonic()

        def on_finish(pose, error=""):
            with self.lock:
                attempt["done"] = True
                if pose is not None:
                    attempt["result"] = rig.pose_to_transform(pose)
                    attempt["ok_at"] = time.monotonic()
                else:
                    attempt["error"] = str(error)
                    attempt["failed_at"] = time.monotonic()

        self.tracker.localize_in_map(
            p["map_dir"], stamp, guess, list(frame), settings, lambda: None, on_finish
        )
        self.get_logger().info(
            f"localizing in {p['map_dir']} (attempt {self.loc_attempts})"
        )

    def update_localization(self, stamp, frame, slam_world_t_rig):
        """Advance the LOCALIZING state; True once the published pose can be trusted."""
        with self.lock:
            attempt = dict(self.loc)
        if not attempt:
            self.start_localization(stamp, frame)
            return False
        if not attempt["done"]:
            return False
        if attempt["result"] is None:
            if time.monotonic() - attempt["failed_at"] >= self.p["relocalize_retry_s"]:
                self.get_logger().warn(
                    f"localization failed ({attempt.get('error', '')}), retrying"
                )
                self.start_localization(stamp, frame)
            return False
        # Success: wait until the SLAM pose carries the result (moved on by odometry since then)
        vo_then = next((m for s, m in self.vo_history if s == attempt["stamp"]), None)
        vo_now = self.vo_history[-1][1] if self.vo_history else None
        settled = False
        if vo_then is not None and vo_now is not None and slam_world_t_rig is not None:
            expected = attempt["result"] @ geometry.invert(vo_then) @ vo_now
            settled = (
                np.linalg.norm(expected[:3, 3] - slam_world_t_rig[:3, 3])
                < SETTLE_TOLERANCE_M
            )
        if not settled and time.monotonic() - attempt["ok_at"] < SETTLE_TIMEOUT_S:
            return False
        if not settled:
            self.get_logger().warn(
                "localized, but the SLAM pose never matched the result; publishing anyway"
            )
        self.localized_after_s = time.monotonic() - self.loc_started
        q, t = geometry.split_transform(self.frames.to_base(attempt["result"]))
        self.get_logger().info(
            f"LOCALIZED after {self.localized_after_s:.1f} s ({self.loc_attempts} attempt(s)) "
            f"at x {t[0]:.2f} y {t[1]:.2f} yaw "
            f"{math.degrees(geometry.yaw_of(self.frames.to_base(attempt['result']))):.1f} deg"
        )
        return True

    # --- tracking ---------------------------------------------------------------

    def on_pair(self, left_msg, right_msg):
        stamp = stamp_ns(left_msg.header)
        self.window.pairs += 1
        self.total.pairs += 1
        if self.last_stamp is not None:
            gap = stamp - self.last_stamp
            if gap <= 0:
                return
            if self.frame_period_ns is None or gap < self.frame_period_ns:
                self.frame_period_ns = max(gap, 1)
            missed = round(gap / self.frame_period_ns) - 1
            if missed > 0:
                self.window.dropped += missed
                self.total.dropped += missed
        self.last_stamp = stamp

        if self.tracker is None and not self.try_init():
            return
        frame = (images.to_array(left_msg), images.to_array(right_msg))
        t0 = time.perf_counter()
        estimate, slam_pose = self.tracker.track(stamp, frame)
        dt = time.perf_counter() - t0
        for w in (self.window, self.total):
            w.tracked += 1
            w.track_s.append(dt)

        world_from_rig = estimate.world_from_rig
        if world_from_rig is None:
            self.window.lost += 1
            self.total.lost += 1
            if self.state in (LOCALIZED, MAPPING):
                self.state = LOST
            return
        vo = rig.pose_to_transform(world_from_rig.pose)
        self.vo_history.append((stamp, vo))
        slam = rig.pose_to_transform(slam_pose) if slam_pose is not None else None
        if self.state == LOST:
            self.state = LOCALIZED if self.p["mode"] == "localization" else MAPPING

        if self.state == LOCALIZING and self.update_localization(stamp, frame, slam):
            self.state = LOCALIZED

        header_stamp = left_msg.header.stamp
        base = self.p["base_frame"]
        self.odom_pub.publish(
            odometry_msg(
                header_stamp, self.p["odom_frame"], base, self.frames.to_base(vo)
            )
        )
        if slam is not None and self.state in (LOCALIZED, MAPPING):
            self.loc_pub.publish(
                odometry_msg(
                    header_stamp, self.p["map_frame"], base, self.frames.to_base(slam)
                )
            )
        latency = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        self.window.latency_s.append(latency)
        self.total.latency_s.append(latency)

    # --- map saving -------------------------------------------------------------

    def on_save_map(self, request, response):
        if self.tracker is None or not self.p["map_dir"]:
            response.success = False
            response.message = (
                "no tracker yet" if self.tracker is None else "map_dir not set"
            )
            return response
        done = threading.Event()
        result = {}

        def on_saved(ok):
            result["ok"] = bool(ok)
            done.set()

        self.tracker.save_map(self.p["map_dir"], on_saved)
        response.success = done.wait(120.0) and result.get("ok", False)
        response.message = f"map {'saved to' if response.success else 'NOT saved to'} {self.p['map_dir']}"
        self.get_logger().info(response.message)
        return response

    # --- status -----------------------------------------------------------------

    def summary(self, w):
        elapsed = max(time.monotonic() - w.start, 1e-6)
        track_ms = np.array(w.track_s) * 1e3 if w.track_s else np.zeros(1)
        latency_ms = np.array(w.latency_s) * 1e3 if w.latency_s else np.zeros(1)
        return {
            "state": self.state,
            "pairs_hz": round(w.pairs / elapsed, 1),
            "tracked_hz": round(w.tracked / elapsed, 1),
            "dropped": w.dropped,
            "lost": w.lost,
            "track_ms_mean": round(float(track_ms.mean()), 2),
            "track_ms_max": round(float(track_ms.max()), 2),
            "latency_ms_mean": round(float(latency_ms.mean()), 1),
            "latency_ms_max": round(float(latency_ms.max()), 1),
            "localize_attempts": self.loc_attempts,
            "localized_after_s": (
                round(self.localized_after_s, 1) if self.localized_after_s else ""
            ),
        }

    def publish_status(self):
        s = self.summary(self.window)
        self.window.reset()
        level = {
            LOCALIZED: DiagnosticStatus.OK,
            MAPPING: DiagnosticStatus.OK,
            LOCALIZING: DiagnosticStatus.WARN,
            WAITING: DiagnosticStatus.WARN,
        }.get(self.state, DiagnosticStatus.ERROR)
        status = DiagnosticStatus(
            level=level,
            name="cuvslam",
            message=self.state,
            values=[KeyValue(key=k, value=str(v)) for k, v in s.items()],
        )
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.status_pub.publish(msg)
        if time.monotonic() - self.last_log >= LOG_PERIOD_S:
            self.last_log = time.monotonic()
            t = self.summary(self.total)
            self.get_logger().info(
                f"{s['state']}: {s['tracked_hz']} Hz tracked of {s['pairs_hz']} Hz, track "
                f"{s['track_ms_mean']} ms (max {s['track_ms_max']}), latency "
                f"{s['latency_ms_mean']} ms | total: dropped {t['dropped']}, lost {t['lost']}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = CuvslamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
