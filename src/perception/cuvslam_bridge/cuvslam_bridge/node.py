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

Subscribes the left/right infrared images (exact-time pairs) and their camera_info and publishes:

  odometry_topic      nav_msgs/Odometry, visual odometry of base_link in odom_frame (smooth)
  localization_topic  nav_msgs/Odometry, base_link in map_frame
  status_topic        diagnostic_msgs/DiagnosticArray at 1 Hz: state, rates, per-frame time,
                      dropped frames, map fixes, latency (the numbers to record while driving)

Modes:
  localization  Visual odometry on every frame (no SLAM), plus map fixes: every fix_period_s a
                separate process localizes the latest frame in map_dir (localizer.py) and the
                node updates its map <- odometry correction. The localization pose is that
                correction applied to the odometry: 60 Hz, small steps at each fix, no loop
                closure jumps. Keep the car still until the state is LOCALIZED.
  slam          cuVSLAM odometry + SLAM building a new map (loop closure jumps in the
                localization pose); save it with the ~/save_map service.
No TF is published.
"""

import math
import threading
import time
from collections import deque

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

WAITING = "WAITING_FOR_CAMERA"  # no camera_info / TF yet, or localizer process starting
LOCALIZING = "LOCALIZING"  # no accepted map fix since start or since odometry was lost
LOCALIZED = "LOCALIZED"
MAPPING = "MAPPING"
LOST = "LOST"  # visual odometry failed on the last frame

SEARCH_KEYS = (
    "horizontal_search_radius",
    "horizontal_step",
    "vertical_search_radius",
    "vertical_step",
    "angular_step_rads",
)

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
    "fix.period_s": 0.5,
    "fix.horizontal_search_radius": 0.5,
    "fix.horizontal_step": 0.25,
    "fix.vertical_search_radius": 0.2,
    "fix.vertical_step": 0.1,
    "fix.angular_step_rads": 0.05,
    "fix.max_jump_m": 0.5,
    "fix.max_jump_deg": 10.0,
    "fix.max_rejected": 3,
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
# A fix turned more than this from the estimate matched the corridor facing backwards (seen on
# 27 % of cross-drive fixes on double_loop vs the multi_loop map): ignored, never acted on
FLIP_DEG = 90.0
STATUS_PERIOD_S = 1.0
LOG_PERIOD_S = 10.0
VO_HISTORY = 900  # frames of odometry kept to match fixes (15 s at 60 Hz)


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


def jump(a, b):
    """(translation m, rotation deg) between two 4x4 transforms."""
    d = geometry.invert(a) @ b
    angle = math.acos(max(-1.0, min(1.0, (np.trace(d[:3, :3]) - 1.0) / 2.0)))
    return float(np.linalg.norm(d[:3, 3])), math.degrees(angle)


class Window:
    """Counts and times since the last status message (or since start)."""

    def __init__(self):
        self.start = time.monotonic()
        self.pairs = self.tracked = self.dropped = self.lost = 0
        self.fixes_ok = self.fixes_failed = self.fixes_rejected = self.fixes_flipped = 0
        self.track_s, self.latency_s, self.fix_s, self.fix_step_m = [], [], [], []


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
        self.localizer = None
        self.infos = {}
        self.state = WAITING
        self.correction = None  # map_T_world(VO), rig coordinates
        self.pending = None  # LOCALIZING: correction from a fix awaiting a second one
        self.vo_history = deque(maxlen=VO_HISTORY)  # (stamp, world_T_rig)
        self.last_map_pose = None  # last published map_T_rig, guess after odometry loss
        self.last_request = 0.0
        self.rejected_in_row = 0
        self.localize_started = None
        self.localized_after_s = None
        self.last_fix_time = None
        self.last_stamp = None
        self.frame_period_ns = None
        self.window, self.total = Window(), Window()
        self.last_log = time.monotonic()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        image_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        transport = p["image_transport"]
        image_type = Image if transport in ("", "raw") else CompressedImage
        subs = [
            Subscriber(
                self,
                image_type,
                rig.image_topic(p[key], transport),
                qos_profile=image_qos,
            )
            for key in ("left_image_topic", "right_image_topic")
        ]
        self.sync = TimeSynchronizer(subs, 6)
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
        if p["mode"] == "slam":
            self.create_service(Trigger, "~/save_map", self.on_save_map)
        self.get_logger().info(
            f"cuVSLAM {cuvslam.get_version()}, mode {p['mode']}, map {p['map_dir'] or '-'}"
        )

    # --- setup ----------------------------------------------------------------

    def tracker_params(self, slam):
        p = self.p
        params = {
            "odometry": {
                k.split(".", 1)[1]: v for k, v in p.items() if k.startswith("odometry.")
            },
            "slam": {
                k.split(".", 1)[1]: v for k, v in p.items() if k.startswith("slam.")
            },
        }
        params["slam"]["enabled"] = slam
        return params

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
        self.frames = rig.RigToBase(
            geometry.make_transform((r.x, r.y, r.z, r.w), (t.x, t.y, t.z))
        )
        cameras = rig.stereo_from_infos(
            self.infos["l"], self.infos["r"], p["right_cx_offset_px"]
        )
        localization = p["mode"] == "localization"
        self.tracker = rig.make_tracker(
            self.cuvslam, *cameras, self.tracker_params(slam=not localization)
        )
        if localization:
            self.localizer = rig_localizer(cameras, self.tracker_params(slam=True), p)
            self.state = LOCALIZING
        else:
            self.state = MAPPING
        left, _, baseline = cameras
        self.get_logger().info(
            f"tracker ready: {left.width}x{left.height}, fx {left.fx:.2f}, "
            f"baseline {baseline * 1e3:.2f} mm, right cx offset {p['right_cx_offset_px']} px"
        )
        return True

    # --- map fixes (localization mode) -----------------------------------------

    def search_settings(self, group):
        return {k: float(self.p[f"{group}.{k}"]) for k in SEARCH_KEYS}

    def initial_guess(self):
        """map_T_rig: the last known pose, else initial_x/y/yaw."""
        if self.last_map_pose is not None:
            return self.last_map_pose
        p = self.p
        yaw = p["initial_yaw"]
        map_t_base = geometry.make_transform(
            (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
            (p["initial_x"], p["initial_y"], 0.0),
        )
        return self.frames.to_rig(map_t_base)

    def maybe_request_fix(self, stamp, frame, vo):
        loc = self.localizer
        if not loc.ready or loc.busy:
            return
        now = time.monotonic()
        if self.state == LOCALIZED and now - self.last_request < self.p["fix.period_s"]:
            return
        if self.state == LOCALIZED:
            guess, group = self.correction @ vo, "fix"
        else:
            guess, group = self.initial_guess(), "localization"
            if self.localize_started is None:
                self.localize_started = now
        loc.request(stamp, frame, guess, self.search_settings(group))
        self.last_request = now

    def handle_fix(self, result):
        stamp, map_t_rig, error, seconds = result
        for w in (self.window, self.total):
            w.fix_s.append(seconds)
        vo_then = next((m for s, m in reversed(self.vo_history) if s == stamp), None)
        if map_t_rig is None or vo_then is None:
            for w in (self.window, self.total):
                w.fixes_failed += 1
            if map_t_rig is None and self.state == LOCALIZING:
                self.get_logger().warn(
                    f"localization failed: {error}", throttle_duration_sec=5.0
                )
            return
        candidate = map_t_rig @ geometry.invert(vo_then)  # map_T_world(odometry)
        max_m, max_deg = self.p["fix.max_jump_m"], self.p["fix.max_jump_deg"]

        if self.state == LOCALIZED:
            step_m, step_deg = jump(self.correction @ vo_then, map_t_rig)
            if step_deg > FLIP_DEG:
                self.count("fixes_flipped")  # known failure: matched facing backwards
                return
            if step_m > max_m or step_deg > max_deg:
                self.rejected_in_row += 1
                self.count("fixes_rejected")
                self.get_logger().warn(
                    f"rejected a map fix {step_m:.2f} m / {step_deg:.1f} deg away "
                    f"({self.rejected_in_row} in a row)"
                )
                if self.rejected_in_row >= self.p["fix.max_rejected"]:
                    self.get_logger().warn("fixes keep disagreeing: localizing again")
                    self.state, self.correction, self.pending = LOCALIZING, None, None
                    self.localize_started = None  # time the re-localization from now
                return
            self.rejected_in_row = 0
            self.correction = candidate
            self.last_fix_time = time.monotonic()
            self.count("fixes_ok")
            for w in (self.window, self.total):
                w.fix_step_m.append(step_m)
            return

        # LOCALIZING: a fix only becomes the estimate once the next fix agrees with it
        if self.last_map_pose is not None:
            turned = abs(
                math.degrees(
                    (
                        self.base_yaw(map_t_rig)
                        - self.base_yaw(self.last_map_pose)
                        + math.pi
                    )
                    % (2 * math.pi)
                    - math.pi
                )
            )
            if turned > FLIP_DEG:
                self.count("fixes_flipped")
                return
        self.count("fixes_ok")
        if self.pending is not None:
            step_m, step_deg = jump(self.pending @ vo_then, map_t_rig)
            if step_m <= max_m and step_deg <= max_deg:
                self.state, self.correction, self.pending = LOCALIZED, candidate, None
                self.rejected_in_row = 0
                self.last_fix_time = time.monotonic()
                if self.localize_started is not None:
                    self.localized_after_s = time.monotonic() - self.localize_started
                pose = self.frames.to_base(map_t_rig)
                self.get_logger().info(
                    f"LOCALIZED after {self.localized_after_s or 0.0:.1f} s at x "
                    f"{pose[0, 3]:.2f} y {pose[1, 3]:.2f} yaw "
                    f"{math.degrees(geometry.yaw_of(pose)):.1f} deg (two fixes agree, "
                    f"{step_m * 100:.1f} cm apart; fix took {seconds * 1e3:.0f} ms)"
                )
                return
        self.pending = candidate

    def base_yaw(self, map_t_rig):
        return geometry.yaw_of(self.frames.to_base(map_t_rig))

    def count(self, name):
        for w in (self.window, self.total):
            setattr(w, name, getattr(w, name) + 1)

    # --- tracking ---------------------------------------------------------------

    def count_pair(self, stamp):
        """False if the pair is out of order. Counts frames the camera sent but we never got."""
        for w in (self.window, self.total):
            w.pairs += 1
        if self.last_stamp is not None:
            gap = stamp - self.last_stamp
            if gap <= 0:
                return False
            if self.frame_period_ns is None or gap < self.frame_period_ns:
                self.frame_period_ns = max(gap, 1)
            missed = round(gap / self.frame_period_ns) - 1
            if missed > 0:
                for w in (self.window, self.total):
                    w.dropped += missed
        self.last_stamp = stamp
        return True

    def on_pair(self, left_msg, right_msg):
        stamp = stamp_ns(left_msg.header)
        if not self.count_pair(stamp):
            return
        if self.tracker is None and not self.try_init():
            return
        if self.localizer is not None:
            result = self.localizer.poll()
            if result is not None:
                self.handle_fix(result)

        frame = (images.to_array(left_msg), images.to_array(right_msg))
        t0 = time.perf_counter()
        estimate, slam_pose = self.tracker.track(stamp, frame)
        dt = time.perf_counter() - t0
        for w in (self.window, self.total):
            w.tracked += 1
            w.track_s.append(dt)

        world_from_rig = estimate.world_from_rig
        if world_from_rig is None:
            for w in (self.window, self.total):
                w.lost += 1
            if self.state != LOST:
                self.get_logger().warn("visual odometry lost")
            # odometry restarts in a new frame: the correction no longer applies
            self.state, self.correction, self.pending = LOST, None, None
            self.localize_started = None
            self.vo_history.clear()
            return
        if self.state == LOST:
            self.state = LOCALIZING if self.localizer is not None else MAPPING
        vo = rig.pose_to_transform(world_from_rig.pose)
        self.vo_history.append((stamp, vo))

        header_stamp = left_msg.header.stamp
        base = self.p["base_frame"]
        self.odom_pub.publish(
            odometry_msg(
                header_stamp, self.p["odom_frame"], base, self.frames.to_base(vo)
            )
        )
        map_t_rig = None
        if self.localizer is not None:
            self.maybe_request_fix(stamp, frame, vo)
            if self.state == LOCALIZED:
                map_t_rig = self.correction @ vo
        elif slam_pose is not None:
            map_t_rig = rig.pose_to_transform(slam_pose)
        if map_t_rig is not None:
            self.last_map_pose = map_t_rig
            self.loc_pub.publish(
                odometry_msg(
                    header_stamp,
                    self.p["map_frame"],
                    base,
                    self.frames.to_base(map_t_rig),
                )
            )
        latency = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        for w in (self.window, self.total):
            w.latency_s.append(latency)

    # --- map saving (slam mode) -------------------------------------------------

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
        verb = "saved to" if response.success else "NOT saved to"
        response.message = f"map {verb} {self.p['map_dir']}"
        self.get_logger().info(response.message)
        return response

    # --- status -----------------------------------------------------------------

    def summary(self, w):
        elapsed = max(time.monotonic() - w.start, 1e-6)

        def stats(values, scale):
            a = np.array(values) * scale if values else np.zeros(1)
            return round(float(a.mean()), 2), round(float(a.max()), 2)

        track_mean, track_max = stats(w.track_s, 1e3)
        latency_mean, latency_max = stats(w.latency_s, 1e3)
        fix_mean, fix_max = stats(w.fix_s, 1e3)
        step_mean, step_max = stats(w.fix_step_m, 100.0)
        age = time.monotonic() - self.last_fix_time if self.last_fix_time else None
        return {
            "state": self.state,
            "pairs_hz": round(w.pairs / elapsed, 1),
            "tracked_hz": round(w.tracked / elapsed, 1),
            "dropped": w.dropped,
            "lost": w.lost,
            "track_ms_mean": track_mean,
            "track_ms_max": track_max,
            "latency_ms_mean": latency_mean,
            "latency_ms_max": latency_max,
            "fixes_ok": w.fixes_ok,
            "fixes_failed": w.fixes_failed,
            "fixes_rejected": w.fixes_rejected,
            "fixes_flipped": w.fixes_flipped,
            "fix_ms_mean": fix_mean,
            "fix_ms_max": fix_max,
            "fix_step_cm_mean": step_mean,
            "fix_step_cm_max": step_max,
            "last_fix_age_s": round(age, 2) if age is not None else "",
            "localized_after_s": (
                round(self.localized_after_s, 1) if self.localized_after_s else ""
            ),
        }

    def publish_status(self):
        if self.localizer is not None:
            # results and the ready message also arrive while no images do
            result = self.localizer.poll()
            if result is not None:
                self.handle_fix(result)
        s = self.summary(self.window)
        self.window = Window()
        level = {
            LOCALIZED: DiagnosticStatus.OK,
            MAPPING: DiagnosticStatus.OK,
            LOCALIZING: DiagnosticStatus.WARN,
            WAITING: DiagnosticStatus.WARN,
        }.get(self.state, DiagnosticStatus.ERROR)
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [
            DiagnosticStatus(
                level=level,
                name="cuvslam",
                message=self.state,
                values=[KeyValue(key=k, value=str(v)) for k, v in s.items()],
            )
        ]
        self.status_pub.publish(msg)
        if time.monotonic() - self.last_log >= LOG_PERIOD_S:
            self.last_log = time.monotonic()
            t = self.summary(self.total)
            self.get_logger().info(
                f"{s['state']}: {s['tracked_hz']} of {s['pairs_hz']} Hz, track "
                f"{s['track_ms_mean']} ms (max {s['track_ms_max']}), fixes {s['fixes_ok']} ok "
                f"{s['fixes_failed']} failed {s['fixes_rejected']} rejected {s['fixes_flipped']} "
                f"flipped, fix "
                f"{s['fix_ms_mean']} ms, step {s['fix_step_cm_mean']} cm (max "
                f"{s['fix_step_cm_max']}) | total: dropped {t['dropped']}, lost {t['lost']}, "
                f"fixes {t['fixes_ok']}/{t['fixes_ok'] + t['fixes_failed'] + t['fixes_rejected'] + t['fixes_flipped']}"
            )

    def destroy_node(self):
        if self.localizer is not None:
            self.localizer.close()
        return super().destroy_node()


def rig_localizer(cameras, params, p):
    from cuvslam_bridge.localizer import Localizer

    return Localizer(cameras, params, p["map_dir"])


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
