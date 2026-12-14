#!/usr/bin/env python3
import json
import math
import time
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Convert a quaternion orientation into a planar yaw angle (radians)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Normalize an angle in radians to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle

# Start node with namespace: ros2 run bumperbot_utils object_search_node --ros-args -r __ns:=/leader
class ObjectSearchNode(Node):
    """SLAM-free search controller that explores unvisited areas using odometry and lidar,
    approaches a detected target object while tracking it with pan/tilt servos, logs arrival,
    and stops at a configured standoff distance.
    """

    def __init__(self):
        super().__init__("object_search_node")

        # Relative topic names so ROS 2 automatically applies the active node namespace
        self.declare_parameter("target_object", "sports ball")
        self.declare_parameter("detections_topic", "camera/yolo_detections")
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("odom_topic", "odom")
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        self.declare_parameter("goal_pose_topic", "goal_pose")
        self.declare_parameter("servo_pan_topic", "servo_s2")
        self.declare_parameter("servo_tilt_topic", "servo_s3")
        self.declare_parameter("use_goal_pose_for_approach", False)

        # Exploration & safety parameters
        self.declare_parameter("cell_size", 0.5)
        self.declare_parameter("min_obstacle_dist", 0.35)
        self.declare_parameter("max_linear_speed", 0.18)
        self.declare_parameter("max_angular_speed", 0.65)
        self.declare_parameter("approach_linear_speed", 0.14)
        self.declare_parameter("target_lost_timeout", 3.0)
        self.declare_parameter("control_rate", 10.0)

        # Camera tracking & area-based distance parameters (calibrated like FollowMeNode)
        self.declare_parameter("img_width", 640.0)
        self.declare_parameter("img_height", 480.0)
        self.declare_parameter("init_pan", 90.0)
        self.declare_parameter("init_tilt", 45.0)
        self.declare_parameter("pan_gain", 0.075)
        self.declare_parameter("tilt_gain", 0.075)
        self.declare_parameter("deadzone_x", 25.0)
        self.declare_parameter("deadzone_y", 15.0)
        self.declare_parameter("smoothing_factor", 0.3)
        self.declare_parameter("area_scale_k", 5000.0)
        self.declare_parameter("max_estimated_dist", 2.5)
        self.declare_parameter("stop_distance", 0.6)
        self.declare_parameter("approach_tolerance", 0.12)
        self.declare_parameter("goal_publish_interval", 0.6)

        self.target_object = str(self.get_parameter("target_object").value).strip().lower()
        detections_topic = str(self.get_parameter("detections_topic").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        goal_pose_topic = str(self.get_parameter("goal_pose_topic").value)
        servo_pan_topic = str(self.get_parameter("servo_pan_topic").value)
        servo_tilt_topic = str(self.get_parameter("servo_tilt_topic").value)
        self.use_goal_pose = bool(self.get_parameter("use_goal_pose_for_approach").value)

        self.cell_size = float(self.get_parameter("cell_size").value)
        self.min_obstacle_dist = float(self.get_parameter("min_obstacle_dist").value)
        self.max_lin_vel = float(self.get_parameter("max_linear_speed").value)
        self.max_ang_vel = float(self.get_parameter("max_angular_speed").value)
        self.approach_lin_vel = float(self.get_parameter("approach_linear_speed").value)
        self.target_lost_timeout = float(self.get_parameter("target_lost_timeout").value)
        control_rate = float(self.get_parameter("control_rate").value)

        self.img_w = float(self.get_parameter("img_width").value)
        self.img_h = float(self.get_parameter("img_height").value)
        self.center_x = self.img_w / 2.0
        self.center_y = self.img_h / 2.0
        self.current_pan = float(self.get_parameter("init_pan").value)
        self.current_tilt = float(self.get_parameter("init_tilt").value)
        self.pan_gain = float(self.get_parameter("pan_gain").value)
        self.tilt_gain = float(self.get_parameter("tilt_gain").value)
        self.deadzone_x = float(self.get_parameter("deadzone_x").value)
        self.deadzone_y = float(self.get_parameter("deadzone_y").value)
        self.smoothing_factor = float(self.get_parameter("smoothing_factor").value)
        self.area_scale_k = float(self.get_parameter("area_scale_k").value)
        self.max_estimated_dist = float(self.get_parameter("max_estimated_dist").value)
        self.stop_distance = float(self.get_parameter("stop_distance").value)
        self.approach_tolerance = float(self.get_parameter("approach_tolerance").value)
        self.goal_publish_interval = float(self.get_parameter("goal_publish_interval").value)

        # Robot pose and exploration memory
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.has_odom = False

        self.latest_scan: Optional[LaserScan] = None
        self.visited_cells: Set[Tuple[int, int]] = set()
        self.visit_counts: Dict[Tuple[int, int], int] = {}

        # State machine: SEARCHING -> APPROACHING -> ARRIVED_STOPPED
        self.state = "SEARCHING"
        self.last_target_seen_time = 0.0
        self.last_goal_time = 0.0
        self.last_turn_sign = 1.0
        self.latest_target_bbox: Optional[Tuple[float, float, float, float]] = None
        self.latest_estimated_dist: Optional[float] = None

        # ROS 2 publishers and subscribers (sensor QoS for scan/odom)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.goal_pub = self.create_publisher(PoseStamped, goal_pose_topic, 10)
        self.servo_pan_pub = self.create_publisher(Float32, servo_pan_topic, 10)
        self.servo_tilt_pub = self.create_publisher(Float32, servo_tilt_topic, 10)

        self.create_subscription(LaserScan, scan_topic, self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(String, detections_topic, self.detections_callback, 10)

        self.timer = self.create_timer(1.0 / control_rate, self.control_loop)
        self.get_logger().info(
            f"ObjectSearchNode initialized in namespace '{self.get_namespace()}'. "
            f"Searching for '{self.target_object}' on '{detections_topic}'."
        )

    def odom_callback(self, msg: Odometry):
        """Update robot pose and record visited grid cells from odometry."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self.x = float(pos.x)
        self.y = float(pos.y)
        self.yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self.has_odom = True

        cell = self._world_to_cell(self.x, self.y)
        self.visited_cells.add(cell)
        self.visit_counts[cell] = self.visit_counts.get(cell, 0) + 1

    def scan_callback(self, msg: LaserScan):
        """Cache the latest 2D lidar scan."""
        self.latest_scan = msg

    def _extract_matching_detections(self, payload: str) -> List[dict]:
        """Parse YOLO JSON detection list and return entries matching target_object."""
        if not self.target_object:
            return []

        try:
            detections = json.loads(payload)
        except json.JSONDecodeError:
            return []

        if not isinstance(detections, list):
            return []

        matches: List[dict] = []
        for det in detections:
            if not isinstance(det, dict):
                continue
            det_class = str(det.get("class", "")).strip().lower()
            if det_class == self.target_object or self.target_object in det_class:
                matches.append(det)

        return matches

    def _update_camera_tracking(self, x_c: float, y_c: float):
        """Fix pan/tilt servos onto the target bounding-box center."""
        error_x = self.center_x - x_c
        error_y = self.center_y - y_c

        target_pan = self.current_pan
        target_tilt = self.current_tilt

        if abs(error_x) > self.deadzone_x:
            target_pan += error_x * self.pan_gain
        if abs(error_y) > self.deadzone_y:
            target_tilt += error_y * self.tilt_gain

        new_pan = (self.smoothing_factor * target_pan) + (
            (1.0 - self.smoothing_factor) * self.current_pan
        )
        new_tilt = (self.smoothing_factor * target_tilt) + (
            (1.0 - self.smoothing_factor) * self.current_tilt
        )

        if abs(new_pan - self.current_pan) > 0.5 or abs(new_tilt - self.current_tilt) > 0.5:
            self.current_pan = max(10.0, min(170.0, new_pan))
            self.current_tilt = max(10.0, min(170.0, new_tilt))
            self.servo_pan_pub.publish(Float32(data=float(self.current_pan)))
            self.servo_tilt_pub.publish(Float32(data=float(self.current_tilt)))

    def _estimate_distance_from_bbox(self, bbox) -> Optional[float]:
        """Estimate target distance (meters) from bounding-box area [x_c, y_c, w, h]."""
        if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
            return None
        w = float(bbox[2])
        h = float(bbox[3])
        area = w * h
        if area <= 1.0:
            return None
        raw_dist = self.area_scale_k / area
        return max(0.0, min(self.max_estimated_dist, raw_dist))

    def _send_linear_goal_pose(self, x_offset: float):
        """Optionally publish a relative base_link PoseStamped goal."""
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = "base_link"
        goal.pose.position.x = float(x_offset)
        goal.pose.position.y = 0.0
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def detections_callback(self, msg: String):
        """Process incoming YOLO detections, track target with camera, and update search state."""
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

        now = time.monotonic()
        self.last_target_seen_time = now

        bbox = best_det.get("bbox")
        if isinstance(bbox, (list, tuple)) and len(bbox) >= 4:
            x_c = float(bbox[0])
            y_c = float(bbox[1])
            self.latest_target_bbox = (x_c, y_c, float(bbox[2]), float(bbox[3]))
            self.latest_estimated_dist = self._estimate_distance_from_bbox(bbox)
            self._update_camera_tracking(x_c, y_c)
        else:
            self.latest_target_bbox = None
            self.latest_estimated_dist = None

        if self.state == "SEARCHING":
            self.state = "APPROACHING"
            dist_str = (
                f"{self.latest_estimated_dist:.2f}m"
                if self.latest_estimated_dist is not None
                else "unknown distance"
            )
            self.get_logger().info(
                f"Target '{self.target_object}' found ({dist_str}). Approaching target..."
            )

    def _world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        """Map world coordinates (meters) to discrete grid cell indices."""
        return (int(math.floor(x / self.cell_size)), int(math.floor(y / self.cell_size)))

    def _sector_clearance(
        self, scan: LaserScan, angle_min_rel: float, angle_max_rel: float
    ) -> float:
        """Compute conservative obstacle clearance within a relative angular sector (radians)."""
        distances = []
        n = len(scan.ranges)
        if n == 0:
            return 0.0

        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue
            angle = normalize_angle(scan.angle_min + i * scan.angle_increment)
            if angle_min_rel <= angle <= angle_max_rel:
                distances.append(r)

        if not distances:
            return 0.0

        distances.sort()
        percentile_idx = max(0, len(distances) // 4)
        return distances[percentile_idx]

    def _choose_search_twist(self) -> Twist:
        """Select velocity commands balancing obstacle clearance, unvisited cells, and smooth turning."""
        twist = Twist()
        if self.latest_scan is None:
            return twist

        scan = self.latest_scan
        front_clear = self._sector_clearance(scan, -0.35, 0.35)

        if front_clear < self.min_obstacle_dist:
            left_clear = self._sector_clearance(scan, 0.35, 1.35)
            right_clear = self._sector_clearance(scan, -1.35, -0.35)
            turn_dir = 1.0 if left_clear >= right_clear else -1.0
            self.last_turn_sign = turn_dir
            twist.linear.x = 0.0
            twist.angular.z = turn_dir * self.max_ang_vel
            return twist

        candidate_offsets = [-1.05, -0.70, -0.35, 0.0, 0.35, 0.70, 1.05]
        lookahead_dist = max(0.8, min(1.5, front_clear * 0.7))

        best_score = -1e9
        best_offset = 0.0

        for offset in candidate_offsets:
            clearance = self._sector_clearance(scan, offset - 0.18, offset + 0.18)
            effective_dist = min(clearance, lookahead_dist)

            if effective_dist < self.min_obstacle_dist:
                continue

            world_angle = normalize_angle(self.yaw + offset)
            gx = self.x + effective_dist * math.cos(world_angle)
            gy = self.y + effective_dist * math.sin(world_angle)
            cell = self._world_to_cell(gx, gy)

            visits = self.visit_counts.get(cell, 0)
            unvisited_bonus = 2.0 if visits == 0 else -1.2 * visits
            turn_penalty = -0.25 * abs(offset)
            clearance_score = min(clearance, 3.0)

            score = clearance_score + unvisited_bonus + turn_penalty
            if score > best_score:
                best_score = score
                best_offset = offset

        if best_score <= -1e8:
            twist.linear.x = 0.0
            twist.angular.z = self.last_turn_sign * self.max_ang_vel
            return twist

        if abs(best_offset) > 0.25:
            twist.angular.z = max(
                -self.max_ang_vel, min(self.max_ang_vel, best_offset * 1.4)
            )
            twist.linear.x = self.max_lin_vel * 0.55
        else:
            twist.angular.z = best_offset * 0.8
            twist.linear.x = self.max_lin_vel

        return twist

    def _compute_approach_twist(self) -> Tuple[Twist, bool]:
        """Compute movement toward target until stop_distance is reached.
        Returns (twist, reached_target).
        """
        twist = Twist()

        front_clear = (
            self._sector_clearance(self.latest_scan, -0.30, 0.30)
            if self.latest_scan is not None
            else float("inf")
        )
        if front_clear < self.min_obstacle_dist:
            return twist, True

        pan_offset_rad = math.radians(self.current_pan - 90.0)
        if abs(pan_offset_rad) > 0.08:
            twist.angular.z = max(
                -self.max_ang_vel, min(self.max_ang_vel, pan_offset_rad * 1.2)
            )

        if self.latest_estimated_dist is None:
            return twist, True

        dist = self.latest_estimated_dist
        offset_dist = dist - self.stop_distance

        if offset_dist <= self.approach_tolerance:
            twist.linear.x = 0.0
            return twist, True

        twist.linear.x = max(
            0.05, min(self.approach_lin_vel, offset_dist * 0.4)
        )

        if self.use_goal_pose:
            now = self.get_clock().now()
            if (now.nanoseconds - self.last_goal_time) > int(
                self.goal_publish_interval * 1e9
            ):
                self._send_linear_goal_pose(offset_dist)
                self.last_goal_time = now.nanoseconds

        return twist, False

    def control_loop(self):
        """Main periodic control tick handling SEARCHING, APPROACHING, and ARRIVED_STOPPED."""
        now = time.monotonic()

        if self.state in ("APPROACHING", "ARRIVED_STOPPED"):
            if (now - self.last_target_seen_time) > self.target_lost_timeout:
                self.state = "SEARCHING"
                self.latest_target_bbox = None
                self.latest_estimated_dist = None
                self.get_logger().info(
                    f"Target '{self.target_object}' lost. Resuming search."
                )

        if self.state == "SEARCHING":
            self.cmd_pub.publish(self._choose_search_twist())
            return

        if self.state == "APPROACHING":
            twist, reached = self._compute_approach_twist()
            if reached:
                self.cmd_pub.publish(Twist())
                self.state = "ARRIVED_STOPPED"
                dist_str = (
                    f"{self.latest_estimated_dist:.2f}m"
                    if self.latest_estimated_dist is not None
                    else "target range"
                )
                self.get_logger().info(
                    f"Reached target '{self.target_object}' ({dist_str}). Stopping and locking camera."
                )
            else:
                self.cmd_pub.publish(twist)
            return

        if self.state == "ARRIVED_STOPPED":
            self.cmd_pub.publish(Twist())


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