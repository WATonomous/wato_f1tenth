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
"""Sends the reconstruction lanes to the controller and the local planner, one after the other (run.py).

Starts when the dead man is first held and stops driving by itself at the end. /recon/status says which
lane is being driven, so one recording can be split into its lanes afterwards.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import Bool, String
from wato_msgs.msg import ReferenceTrack, TrackWidth

from recon_lanes.run import LaneRun, load_lanes

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)
RELIABLE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class ReconLanes(Node):
    def __init__(self):
        super().__init__("recon_lanes")
        d = self.declare_parameter
        file = d("lanes_file", "").value
        self.frame = d("frame_id", "map").value
        self.need_costmap = d("use_local_planner", True).value
        self.stale_s = d("pose_timeout_s", 0.5).value
        self.run = LaneRun(
            load_lanes(file),
            d("lanes", ["inner", "center", "outer"]).value,
            speed_mps=d("speed_mps", 1.0).value,
            pause_s=d("pause_s", 5.0).value,
            blend_m=d("blend_m", 5.0).value,
            wheelbase_m=d("wheelbase", 0.324).value,
            understeer=d("understeer_rad_per_mps2", 0.05).value,
            max_steer_rad=d("max_steer_rad", 0.31).value,
        )
        self.pose = self.pose_rx = None
        self.speed = 0.0
        self.armed = self.avoiding = self.costmap = False
        self.told = 0

        self.path_pub = self.create_publisher(
            Path, d("path_topic", "/recon/path").value, LATCHED
        )
        self.track_pub = self.create_publisher(
            ReferenceTrack,
            d("reference_track_topic", "/recon/reference_track").value,
            LATCHED,
        )
        self.status_pub = self.create_publisher(
            String, d("status_topic", "/recon/status").value, LATCHED
        )
        self.create_subscription(
            Odometry, d("odom_topic", "/hal/localization/odom").value, self.on_pose, 10
        )
        self.create_subscription(
            Odometry, d("speed_topic", "/hal/odom").value, self.on_speed, 10
        )
        self.create_subscription(
            Bool,
            d("dead_man_topic", "/hal/dead_man_switch").value,
            self.on_dead_man,
            RELIABLE,
        )
        self.create_subscription(
            Bool,
            d("local_active_topic", "/local_planner/active").value,
            self.on_active,
            LATCHED,
        )
        self.create_subscription(
            OccupancyGrid,
            d("costmap_topic", "/costmap").value,
            self.on_costmap,
            qos_profile_sensor_data,
        )
        self.create_timer(1.0 / d("rate_hz", 20.0).value, self.tick)
        self.say("waiting for the dead man")
        self.get_logger().info(f"Lanes {', '.join(self.run.order)} from {file}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose, self.pose_rx = (p.x, p.y, yaw), self.now_s()

    def on_speed(self, msg):
        self.speed = msg.twist.twist.linear.x

    def on_dead_man(self, msg):
        self.armed = msg.data

    def on_active(self, msg):
        self.avoiding = msg.data

    def on_costmap(self, _msg):
        self.costmap = True

    def say(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    def tick(self):
        now = self.now_s()
        ready = self.pose_rx is not None and now - self.pose_rx < self.stale_s
        if ready and self.need_costmap and not self.costmap:
            ready = False
            if self.armed:
                self.get_logger().warn(
                    "Not starting: no costmap, so obstacles would not be avoided. Set LOCAL_PLANNER=frenet and "
                    "restart world_modeling, or launch with local_planner:=none",
                    throttle_duration_sec=5.0,
                )
        if ready and self.run.update(
            now, *self.pose, self.speed, self.armed, self.avoiding
        ):
            self.send()
        for text in self.run.events[self.told :]:
            self.say(text)
        self.told = len(self.run.events)

    def send(self):
        msg = ReferenceTrack()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.path.header = msg.header
        for (x, y), v, left, right in zip(
            self.run.xy, self.run.speed, self.run.left, self.run.right
        ):
            pose = PoseStamped(header=msg.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.position.z = float(v)  # target speed, as in /global_planner/path
            msg.path.poses.append(pose)
            msg.widths.append(TrackWidth(right_m=float(right), left_m=float(left)))
        self.path_pub.publish(msg.path)
        self.track_pub.publish(msg)


def main():
    rclpy.init()
    node = ReconLanes()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
