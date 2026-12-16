#!/usr/bin/env python3
import json
import math
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion orientation into planar yaw angle (radians)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle (radians) into quaternion (x, y, z, w)."""
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class ObjectSearchNode(Node):
    """Nav2-based search node using local sliding-window goals (no full SLAM map required)
    and fast stuck fallback, without camera servo tracking.
    """

    def __init__(self):
        super().__init__("object_search_node")

        ns = self.get_namespace().strip("/")
        prefix = f"{ns}/" if ns else ""
        self.odom_frame = f"{prefix}odom"
        self.base_frame = f"{prefix}base_link"

        # Target and namespace-relative topics
        self.declare_parameter("target_object", "sports ball")
        self.declare_parameter("detections_topic", "camera/yolo_detections")
        self.declare_parameter("odom_topic", "odom")
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        self.declare_parameter("goal_pose_topic", "goal_pose")
        self.declare_parameter("bt_log_topic", "behavior_tree_log")

        # Sliding-window exploration parameters (1-2 m local window around robot)
        self.declare_parameter("window_step_dist", 1.0)
        self.declare_parameter("goal_reach_dist", 0.35)
        self.declare_parameter("goal_timeout_sec", 6.0)
        self.declare_parameter("stuck_check_sec", 2.2)
        self.declare_parameter("stuck_min_move_m", 0.08)
        self.declare_parameter("target_lost_timeout", 3.0)
        self.declare_parameter("control_rate", 5.0)

        # Bounding-box distance estimation & approach parameters
        self.declare_parameter("area_scale_k", 5000.0)
        self.declare_parameter("max_estimated_dist", 2.0)
        self.declare_parameter("stop_distance", 0.6)
        self.declare_parameter("approach_tolerance", 0.12)
        self.declare_parameter("goal_publish_interval", 0.9)

        self.target_object = str(self.get_parameter("target_object").value).strip().lower()
        detections_topic = str(self.get_parameter("detections_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        goal_pose_topic = str(self.get_parameter("goal_pose_topic").value)
        bt_log_topic = str(self.get_parameter("bt_log_topic").value)

        self.window_step_dist = float(self.get_parameter("window_step_dist").value)
        self.goal_reach_dist = float(self.get_parameter("goal_reach_dist").value)
        self.goal_timeout_sec = float(self.get_parameter("goal_timeout_sec").value)
        self.stuck_check_sec = float(self.get_parameter("stuck_check_sec").value)
        self.stuck_min_move_m = float(self.get_parameter("stuck_min_move_m").value)
        self.target_lost_timeout = float(self.get_parameter("target_lost_timeout").value)
        control_rate = float(self.get_parameter("control_rate").value)

        self.area_scale_k = float(self.get_parameter("area_scale_k").value)
        self.max_estimated_dist = float(self.get_parameter("max_estimated_dist").value)
        self.stop_distance = float(self.get_parameter("stop_distance").value)
        self.approach_tolerance = float(self.get_parameter("approach_tolerance").value)
        self.goal_publish_interval = float(self.get_parameter("goal_publish_interval").value)

        # Robot pose in odom frame
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.has_odom = False

        # Sliding-window search & stuck-fallback state
        self.state = "SEARCHING"  # SEARCHING -> APPROACHING -> ARRIVED_STOPPED
        self.active_goal: Optional[Tuple[float, float]] = None
        self.active_goal_sent_time = 0.0
        self.goal_start_x = 0.0
        self.goal_start_y = 0.0
        self.force_next_goal = False
        self.heading_offsets = [0.0, 0.55, -0.55, 1.15, -1.15, 1.85, -1.85]
        self.heading_idx = 0

        # Detection & stop state
        self.last_target_seen_time = 0.0
        self.last_approach_goal_time = 0.0
        self.latest_estimated_dist: Optional[float] = None
        self.stop_sent = False

        # ROS 2 interfaces
        self.goal_pub = self.create_publisher(PoseStamped, goal_pose_topic, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.create_subscription(Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(String, detections_topic, self.detections_callback, 10)
        self.create_subscription(String, bt_log_topic, self.bt_log_callback, 10)

        self.timer = self.create_timer(1.0 / control_rate, self.control_loop)
        self.get_logger().info(
            f"ObjectSearchNode started in '{self.get_namespace()}' "
            f"(odom='{self.odom_frame}', base='{self.base_frame}'), target='{self.target_object}'."
        )

    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self.x = float(pos.x)
        self.y = float(pos.y)
        self.yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self.has_odom = True

    def bt_log_callback(self, msg: String):
        """Force a new sliding-window goal quickly if Nav2 reports a failure or abort."""
        if self.state != "SEARCHING":
            return
        text = msg.data.lower()
        if any(token in text for token in ("failure", "aborted", "failed", "cancel")):
            self.force_next_goal = True
            self.get_logger().warn(
                "Nav2 BT failure/abort detected -> forcing next sliding-window goal."
            )

    def _publish_stop(self):
        if not self.stop_sent:
            self.cmd_pub.publish(Twist())
            self.stop_sent = True

    def _publish_pose_goal(self, frame_id: str, x: float, y: float, yaw: float):
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = frame_id
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw
        self.stop_sent = False
        self.goal_pub.publish(goal)

    def _send_next_sliding_window_goal(self, now: float):
        """Send a single short-range goal in the local sliding window around current odom pose."""
        offset = self.heading_offsets[self.heading_idx % len(self.heading_offsets)]
        self.heading_idx += 1

        target_yaw = self.yaw + offset
        gx = self.x + self.window_step_dist * math.cos(target_yaw)
        gy = self.y + self.window_step_dist * math.sin(target_yaw)

        self.goal_start_x = self.x
        self.goal_start_y = self.y
        self.active_goal = (gx, gy)
        self.active_goal_sent_time = now
        self.force_next_goal = False
        self._publish_pose_goal(self.odom_frame, gx, gy, target_yaw)
        self.get_logger().info(
            f"Sliding-window goal -> ({gx:.2f}, {gy:.2f}) in '{self.odom_frame}'"
        )

    def _extract_matching_detections(self, payload: str) -> List[dict]:
        if not self.target_object:
            return []
        try:
            detections = json.loads(payload)
        except json.JSONDecodeError:
            return []
        if not isinstance(detections, list):
            return []
        return [
            det
            for det in detections
            if isinstance(det, dict)
            and (
                str(det.get("class", "")).strip().lower() == self.target_object
                or self.target_object in str(det.get("class", "")).strip().lower()
            )
        ]

    def _estimate_distance_from_bbox(self, bbox) -> Optional[float]:
        if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
            return None
        area = float(bbox[2]) * float(bbox[3])
        if area <= 1.0:
            return None
        return max(0.0, min(self.max_estimated_dist, self.area_scale_k / area))

    def detections_callback(self, msg: String):
        matches = self._extract_matching_detections(msg.data.strip())
        if not matches:
            return

        best_det = max(
            matches,
            key=lambda d: (
                float(d["bbox"][2]) * float(d["bbox"][3])
                if isinstance(d.get("bbox"), (list, tuple)) and len(d["bbox"]) >= 4
                else 0.0
            ),
        )

        self.last_target_seen_time = time.monotonic()
        bbox = best_det.get("bbox")
        if isinstance(bbox, (list, tuple)) and len(bbox) >= 4:
            self.latest_estimated_dist = self._estimate_distance_from_bbox(bbox)
        else:
            self.latest_estimated_dist = None

        if self.state == "SEARCHING":
            self.state = "APPROACHING"
            self.active_goal = None
            self.force_next_goal = False
            dist_str = (
                f"{self.latest_estimated_dist:.2f}m"
                if self.latest_estimated_dist is not None
                else "unknown distance"
            )
            self.get_logger().info(
                f"Target '{self.target_object}' found ({dist_str}). Approaching..."
            )

    def control_loop(self):
        now = time.monotonic()

        if self.state in ("APPROACHING", "ARRIVED_STOPPED"):
            if (now - self.last_target_seen_time) > self.target_lost_timeout:
                self.state = "SEARCHING"
                self.latest_estimated_dist = None
                self.active_goal = None
                self.force_next_goal = False
                self.stop_sent = False
                self.get_logger().info(
                    f"Target '{self.target_object}' lost. Resuming sliding-window search."
                )

        if self.state == "SEARCHING":
            if not self.has_odom:
                return

            need_new_goal = self.active_goal is None or self.force_next_goal
            if not need_new_goal and self.active_goal is not None:
                gx, gy = self.active_goal
                dist_to_goal = math.hypot(gx - self.x, gy - self.y)
                elapsed = now - self.active_goal_sent_time
                moved_from_start = math.hypot(
                    self.x - self.goal_start_x, self.y - self.goal_start_y
                )

                timed_out = elapsed > self.goal_timeout_sec
                stuck_no_progress = (elapsed >= self.stuck_check_sec) and (
                    moved_from_start < self.stuck_min_move_m
                )

                if dist_to_goal <= self.goal_reach_dist or timed_out or stuck_no_progress:
                    if stuck_no_progress:
                        self.get_logger().warn(
                            f"Stuck detected (moved {moved_from_start:.2f}m in {elapsed:.1f}s) "
                            "-> switching sliding-window goal."
                        )
                    need_new_goal = True

            if need_new_goal:
                self._send_next_sliding_window_goal(now)
            return

        if self.state == "APPROACHING":
            if self.latest_estimated_dist is None:
                self._publish_stop()
                self.state = "ARRIVED_STOPPED"
                self.get_logger().info(
                    f"Stopped near '{self.target_object}' (no bounding-box distance)."
                )
                return

            offset_dist = self.latest_estimated_dist - self.stop_distance
            if offset_dist <= self.approach_tolerance:
                self._publish_stop()
                self.state = "ARRIVED_STOPPED"
                self.get_logger().info(
                    f"Reached '{self.target_object}' at ~{self.latest_estimated_dist:.2f}m. Stopped."
                )
                return

            if (now - self.last_approach_goal_time) >= self.goal_publish_interval:
                rel_x = max(0.15, min(self.max_estimated_dist, offset_dist))
                self._publish_pose_goal(self.base_frame, rel_x, 0.0, 0.0)
                self.last_approach_goal_time = now
            return

        if self.state == "ARRIVED_STOPPED":
            self._publish_stop()


def main(args=None):
    rclpy.init(args=args)
    node = ObjectSearchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
