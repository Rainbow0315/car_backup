#!/usr/bin/env python
# coding:utf-8
"""Collect navigation test metrics without controlling the robot."""

import json
import math
import os
import re
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class NavTestMonitor(Node):
    def __init__(self):
        super().__init__("nav_test_monitor")
        self.declare_parameter("profile", "unknown")
        self.declare_parameter("route_id", "default")
        self.declare_parameter("test_id", "")
        self.declare_parameter("output_dir", "~/.ros/yahboomcar_nav_metrics")
        self.declare_parameter("report_period", 5.0)
        self.declare_parameter("cmd_active_threshold", 0.03)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("cmd_gap_warn_threshold", 0.35)
        self.declare_parameter("cmd_linear_accel_warn_threshold", 0.8)
        self.declare_parameter("cmd_angular_accel_warn_threshold", 1.5)
        self.declare_parameter("cmd_min_interval_for_accel", 0.02)
        self.declare_parameter("angular_flip_threshold", 0.2)
        self.declare_parameter("pose_jump_threshold", 0.5)
        self.declare_parameter("near_obstacle_range", 0.32)
        self.declare_parameter("front_angle_width", 0.52)
        self.declare_parameter("goal_reached_tolerance", 0.25)
        self.declare_parameter("goal_yaw_tolerance", 0.35)
        self.declare_parameter("goal_reached_hold_time", 1.0)
        self.declare_parameter("stuck_window", 3.0)
        self.declare_parameter("stuck_distance", 0.03)

        self.profile = str(self.get_parameter("profile").value)
        self.route_id = str(self.get_parameter("route_id").value)
        self.test_id = str(self.get_parameter("test_id").value)
        self.output_dir = str(self.get_parameter("output_dir").value)
        self.report_period = max(1.0, float(self.get_parameter("report_period").value))
        self.cmd_active_threshold = max(0.0, float(self.get_parameter("cmd_active_threshold").value))
        self.cmd_timeout = max(0.1, float(self.get_parameter("cmd_timeout").value))
        self.cmd_gap_warn_threshold = max(
            0.0,
            float(self.get_parameter("cmd_gap_warn_threshold").value),
        )
        self.cmd_linear_accel_warn_threshold = max(
            0.0,
            float(self.get_parameter("cmd_linear_accel_warn_threshold").value),
        )
        self.cmd_angular_accel_warn_threshold = max(
            0.0,
            float(self.get_parameter("cmd_angular_accel_warn_threshold").value),
        )
        self.cmd_min_interval_for_accel = max(
            0.0,
            float(self.get_parameter("cmd_min_interval_for_accel").value),
        )
        self.angular_flip_threshold = max(0.0, float(self.get_parameter("angular_flip_threshold").value))
        self.pose_jump_threshold = max(0.0, float(self.get_parameter("pose_jump_threshold").value))
        self.near_obstacle_range = max(0.0, float(self.get_parameter("near_obstacle_range").value))
        self.front_angle_width = max(0.0, float(self.get_parameter("front_angle_width").value))
        self.goal_reached_tolerance = max(0.0, float(self.get_parameter("goal_reached_tolerance").value))
        self.goal_yaw_tolerance = max(0.0, float(self.get_parameter("goal_yaw_tolerance").value))
        self.goal_reached_hold_time = max(0.0, float(self.get_parameter("goal_reached_hold_time").value))
        self.stuck_window = max(1.0, float(self.get_parameter("stuck_window").value))
        self.stuck_distance = max(0.0, float(self.get_parameter("stuck_distance").value))

        self.started_at = time.monotonic()
        self.started_wall_time = datetime.now()

        self.cmd_count = 0
        self.cmd_active = False
        self.cmd_active_seconds = 0.0
        self.last_cmd_time = None
        self.last_cmd_accounted_time = None
        self.cmd_gap_count = 0
        self.cmd_max_gap = 0.0
        self.cmd_interval_sum = 0.0
        self.cmd_interval_count = 0
        self.last_cmd_linear = None
        self.last_cmd_angular = None
        self.cmd_roughness_events = 0
        self.cmd_max_linear_accel = 0.0
        self.cmd_max_angular_accel = 0.0
        self.last_turn_sign = 0
        self.turn_reversals = 0
        self.max_linear_speed = 0.0
        self.max_angular_speed = 0.0

        self.scan_count = 0
        self.min_scan_range = None
        self.min_front_range = None
        self.near_obstacle_samples = 0

        self.pose_count = 0
        self.pose_distance = 0.0
        self.pose_jump_count = 0
        self.amcl_final_xy_stddev = None
        self.amcl_max_xy_stddev = None
        self.amcl_final_yaw_stddev = None
        self.amcl_max_yaw_stddev = None
        self.last_pose = None
        self.last_pose_time = None
        self.pose_history = []
        self.stuck_events = 0
        self.stuck_seconds = 0.0
        self.stuck_now = False
        self.goal_count = 0
        self.latest_goal = None
        self.latest_goal_yaw = None
        self.latest_goal_time = None
        self.goal_start_pose = None
        self.goal_direct_distance = None
        self.goal_path_distance = 0.0
        self.final_goal_distance = None
        self.final_goal_yaw_error = None
        self.goal_reached = False
        self.goal_yaw_reached = False
        self.goal_reached_at = None
        self.goal_within_since = None

        self.odom_count = 0
        self.odom_distance = 0.0
        self.last_odom = None

        self.create_subscription(Twist, "/cmd_vel", self.cmd_callback, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 20)
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.pose_callback, 20)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)
        self.create_timer(self.report_period, self.log_periodic_summary)

        self.get_logger().info(
            "Navigation metrics monitor started for profile '%s' on route '%s'"
            % (self.profile, self.route_id)
        )

    def goal_callback(self, msg):
        now = time.monotonic()
        pose = msg.pose.position
        self.goal_count += 1
        self.latest_goal = (float(pose.x), float(pose.y))
        self.latest_goal_yaw = self._yaw_from_quaternion(msg.pose.orientation)
        self.latest_goal_time = now
        self.goal_start_pose = self.last_pose
        self.goal_direct_distance = (
            self._distance(self.goal_start_pose, self.latest_goal)
            if self.goal_start_pose is not None
            else None
        )
        self.goal_path_distance = 0.0
        self.final_goal_distance = None
        self.final_goal_yaw_error = None
        self.goal_reached = False
        self.goal_yaw_reached = False
        self.goal_reached_at = None
        self.goal_within_since = None

    def cmd_callback(self, msg):
        now = time.monotonic()
        self._update_cmd_active_seconds(now)
        self._update_cmd_gap_metrics(now)

        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        self._update_cmd_smoothness_metrics(now, linear, angular)
        self.cmd_count += 1
        self.max_linear_speed = max(self.max_linear_speed, abs(linear))
        self.max_angular_speed = max(self.max_angular_speed, abs(angular))
        self.cmd_active = (
            abs(linear) >= self.cmd_active_threshold
            or abs(angular) >= self.cmd_active_threshold
        )

        if self.cmd_active and abs(angular) >= self.angular_flip_threshold:
            turn_sign = 1 if angular > 0.0 else -1
            if self.last_turn_sign and turn_sign != self.last_turn_sign:
                self.turn_reversals += 1
            self.last_turn_sign = turn_sign

        self.last_cmd_time = now
        self.last_cmd_accounted_time = now
        self.last_cmd_linear = linear
        self.last_cmd_angular = angular

    def scan_callback(self, msg):
        self.scan_count += 1
        min_range = None
        min_front_range = None
        angle = float(msg.angle_min)
        range_min = max(0.0, float(msg.range_min))
        range_max = float(msg.range_max) if msg.range_max > 0.0 else float("inf")

        for scan_range in msg.ranges:
            value = float(scan_range)
            if math.isfinite(value) and range_min <= value <= range_max:
                min_range = self._min_optional(min_range, value)
                if abs(angle) <= self.front_angle_width:
                    min_front_range = self._min_optional(min_front_range, value)
            angle += float(msg.angle_increment)

        if min_range is not None:
            self.min_scan_range = self._min_optional(self.min_scan_range, min_range)
            if min_range <= self.near_obstacle_range:
                self.near_obstacle_samples += 1
        if min_front_range is not None:
            self.min_front_range = self._min_optional(self.min_front_range, min_front_range)

    def pose_callback(self, msg):
        now = time.monotonic()
        pose = msg.pose.pose.position
        current = (float(pose.x), float(pose.y))
        yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        self._update_amcl_covariance_metrics(msg.pose.covariance)
        self.pose_count += 1

        if self.last_pose is not None:
            step = self._distance(self.last_pose, current)
            self.pose_distance += step
            if self.latest_goal is not None and not self.goal_reached:
                self.goal_path_distance += step
            if step >= self.pose_jump_threshold:
                self.pose_jump_count += 1
        elif self.latest_goal is not None and self.goal_start_pose is None:
            self.goal_start_pose = current
            self.goal_direct_distance = self._distance(current, self.latest_goal)

        if self.last_pose_time is not None:
            dt = min(now - self.last_pose_time, 1.0)
            self._update_stuck_metrics(now, current, dt)

        self._update_goal_metrics(now, current, yaw)
        self.last_pose = current
        self.last_pose_time = now
        self.pose_history.append((now, current))
        self._trim_pose_history(now)

    def odom_callback(self, msg):
        pose = msg.pose.pose.position
        current = (float(pose.x), float(pose.y))
        self.odom_count += 1
        if self.last_odom is not None:
            self.odom_distance += self._distance(self.last_odom, current)
        self.last_odom = current

    def log_periodic_summary(self):
        summary = self.build_summary(final=False)
        self.get_logger().info(
            "profile=%s route=%s duration=%.1fs cmd_active=%.1fs max_v=%.2f max_w=%.2f "
            "cmd_gaps=%d max_gap=%.2fs cmd_rough=%d min_scan=%s min_front=%s goal=%s "
            "goal_dist=%s turn_reversals=%d stuck_events=%d pose_jumps=%d"
            % (
                self.profile,
                self.route_id,
                summary["duration_seconds"],
                summary["cmd_active_seconds"],
                summary["max_linear_speed"],
                summary["max_angular_speed"],
                summary["cmd_gap_count"],
                summary["cmd_max_gap"],
                summary["cmd_roughness_events"],
                self._format_optional(summary["min_scan_range"]),
                self._format_optional(summary["min_front_range"]),
                "reached" if summary["goal_reached"] else "not_reached",
                self._format_optional(summary["final_goal_distance"]),
                summary["turn_reversals"],
                summary["stuck_events"],
                summary["pose_jump_count"],
            )
        )

    def build_summary(self, final):
        now = time.monotonic()
        duration = max(0.0, now - self.started_at)
        self._update_cmd_active_seconds(now)

        summary = {
            "profile": self.profile,
            "route_id": self.route_id,
            "test_id": self.test_id,
            "started_at": self.started_wall_time.isoformat(timespec="seconds"),
            "finished_at": datetime.now().isoformat(timespec="seconds") if final else None,
            "duration_seconds": round(duration, 3),
            "cmd_count": self.cmd_count,
            "cmd_active_seconds": round(self.cmd_active_seconds, 3),
            "cmd_gap_count": self.cmd_gap_count,
            "cmd_max_gap": round(self.cmd_max_gap, 3),
            "cmd_mean_interval": round(self.cmd_interval_sum / self.cmd_interval_count, 3)
            if self.cmd_interval_count
            else None,
            "cmd_roughness_events": self.cmd_roughness_events,
            "cmd_max_linear_accel": round(self.cmd_max_linear_accel, 3),
            "cmd_max_angular_accel": round(self.cmd_max_angular_accel, 3),
            "max_linear_speed": round(self.max_linear_speed, 3),
            "max_angular_speed": round(self.max_angular_speed, 3),
            "turn_reversals": self.turn_reversals,
            "scan_count": self.scan_count,
            "min_scan_range": self._round_optional(self.min_scan_range),
            "min_front_range": self._round_optional(self.min_front_range),
            "near_obstacle_samples": self.near_obstacle_samples,
            "goal_count": self.goal_count,
            "goal_reached": self.goal_reached,
            "goal_reached_at_seconds": self._round_optional(
                None if self.goal_reached_at is None else self.goal_reached_at - self.started_at
            ),
            "goal_elapsed_seconds": self._round_optional(self._goal_elapsed_seconds()),
            "final_goal_distance": self._round_optional(self.final_goal_distance),
            "final_goal_yaw_error": self._round_optional(self.final_goal_yaw_error),
            "goal_yaw_reached": self.goal_yaw_reached,
            "goal_direct_distance": self._round_optional(self.goal_direct_distance),
            "goal_path_distance": round(self.goal_path_distance, 3),
            "goal_path_efficiency": self._round_optional(self._goal_path_efficiency()),
            "pose_count": self.pose_count,
            "pose_distance": round(self.pose_distance, 3),
            "pose_jump_count": self.pose_jump_count,
            "amcl_final_xy_stddev": self._round_optional(self.amcl_final_xy_stddev),
            "amcl_max_xy_stddev": self._round_optional(self.amcl_max_xy_stddev),
            "amcl_final_yaw_stddev": self._round_optional(self.amcl_final_yaw_stddev),
            "amcl_max_yaw_stddev": self._round_optional(self.amcl_max_yaw_stddev),
            "stuck_events": self.stuck_events,
            "stuck_seconds": round(self.stuck_seconds, 3),
            "odom_count": self.odom_count,
            "odom_distance": round(self.odom_distance, 3),
            "recommendations": self.recommendations(),
        }
        return summary

    def write_summary(self):
        summary = self.build_summary(final=True)
        output_dir = Path(os.path.expanduser(self.output_dir))
        output_dir.mkdir(parents=True, exist_ok=True)
        safe_profile = re.sub(r"[^A-Za-z0-9_.-]+", "_", self.profile).strip("_") or "unknown"
        safe_route = re.sub(r"[^A-Za-z0-9_.-]+", "_", self.route_id).strip("_") or "default"
        filename = "nav_metrics_%s_%s.json" % (
            self.started_wall_time.strftime("%Y%m%d_%H%M%S"),
            "%s_%s" % (safe_profile, safe_route),
        )
        path = output_dir / filename
        path.write_text(json.dumps(summary, indent=2, sort_keys=True), encoding="utf-8")
        self.get_logger().info("Navigation metrics written to %s" % path)
        return path

    def recommendations(self):
        items = []
        if self.pose_jump_count:
            items.append("AMCL pose jumps detected; check initial pose, map quality, and AMCL update thresholds.")
        if self.amcl_max_xy_stddev is not None and self.amcl_max_xy_stddev >= 0.35:
            items.append("AMCL position uncertainty is high; verify map quality, initial pose, and particle settings.")
        if self.amcl_max_yaw_stddev is not None and self.amcl_max_yaw_stddev >= 0.5:
            items.append("AMCL yaw uncertainty is high; verify scan matching and odom calibration.")
        if self.stuck_events:
            items.append("Commanded motion with little pose movement detected; reduce local speed or relax near-goal behavior.")
        if self.cmd_gap_count:
            items.append("Control command gaps detected; check controller frequency, CPU load, and Nav2 logs.")
        if self.cmd_roughness_events:
            items.append("Abrupt velocity command changes detected; reduce acceleration limits or angular speed.")
        if self.goal_count and not self.goal_reached:
            items.append("Goal was observed but not reached; compare planner status and local obstacle behavior.")
        if self.goal_reached and not self.goal_yaw_reached and self.final_goal_yaw_error is not None:
            items.append("Goal position was reached but yaw error stayed high; tune rotate-to-goal behavior.")
        elapsed = self._goal_elapsed_seconds()
        if (
            self.goal_reached
            and elapsed is not None
            and self.goal_direct_distance is not None
            and self.goal_direct_distance >= 0.5
            and elapsed / self.goal_direct_distance > 35.0
        ):
            items.append("Goal was reached slowly; compare goal_elapsed_seconds across profiles before promoting.")
        efficiency = self._goal_path_efficiency()
        if self.goal_reached and efficiency is not None and efficiency < 0.45:
            items.append("Goal was reached with inefficient path travel; compare global path and local planner alignment.")
        if self.turn_reversals >= 6:
            items.append("Frequent turn reversals detected; lower alignment critic gains or angular samples for DWA.")
        if self.min_front_range is not None and self.min_front_range <= self.near_obstacle_range:
            items.append("Front obstacle clearance is low; increase inflation or lower speed near obstacles.")
        if not items:
            items.append("No obvious metric warning; compare goal time and clearance across profiles.")
        return items

    def _update_stuck_metrics(self, now, current, dt):
        self._trim_pose_history(now)
        if not self.cmd_active or not self.pose_history:
            self.stuck_now = False
            return

        oldest_time, oldest_pose = self.pose_history[0]
        window_age = now - oldest_time
        moved = self._distance(oldest_pose, current)
        if window_age >= self.stuck_window and moved <= self.stuck_distance:
            self.stuck_seconds += dt
            if not self.stuck_now:
                self.stuck_events += 1
            self.stuck_now = True
        else:
            self.stuck_now = False

    def _update_goal_metrics(self, now, current, yaw):
        if self.latest_goal is None:
            return
        if self.goal_start_pose is None:
            self.goal_start_pose = current
            self.goal_direct_distance = self._distance(current, self.latest_goal)

        distance = self._distance(current, self.latest_goal)
        self.final_goal_distance = distance
        if self.latest_goal_yaw is not None:
            self.final_goal_yaw_error = abs(self._normalize_angle(yaw - self.latest_goal_yaw))
            self.goal_yaw_reached = self.final_goal_yaw_error <= self.goal_yaw_tolerance
        if distance <= self.goal_reached_tolerance:
            if self.goal_within_since is None:
                self.goal_within_since = now
            if now - self.goal_within_since >= self.goal_reached_hold_time:
                if not self.goal_reached:
                    self.goal_reached_at = now
                self.goal_reached = True
        else:
            self.goal_within_since = None

    def _update_cmd_active_seconds(self, now):
        if not self.cmd_active or self.last_cmd_time is None or self.last_cmd_accounted_time is None:
            return

        active_until = min(now, self.last_cmd_time + self.cmd_timeout)
        if active_until > self.last_cmd_accounted_time:
            self.cmd_active_seconds += active_until - self.last_cmd_accounted_time
            self.last_cmd_accounted_time = active_until

        if now >= self.last_cmd_time + self.cmd_timeout:
            self.cmd_active = False
            self.last_turn_sign = 0

    def _update_cmd_gap_metrics(self, now):
        if self.last_cmd_time is None:
            return

        gap = max(0.0, now - self.last_cmd_time)
        self.cmd_interval_sum += gap
        self.cmd_interval_count += 1
        self.cmd_max_gap = max(self.cmd_max_gap, gap)
        if gap >= self.cmd_gap_warn_threshold:
            self.cmd_gap_count += 1

    def _update_cmd_smoothness_metrics(self, now, linear, angular):
        if (
            self.last_cmd_time is None
            or self.last_cmd_linear is None
            or self.last_cmd_angular is None
        ):
            return

        dt = now - self.last_cmd_time
        if dt < self.cmd_min_interval_for_accel:
            return

        linear_accel = abs(linear - self.last_cmd_linear) / dt
        angular_accel = abs(angular - self.last_cmd_angular) / dt
        self.cmd_max_linear_accel = max(self.cmd_max_linear_accel, linear_accel)
        self.cmd_max_angular_accel = max(self.cmd_max_angular_accel, angular_accel)
        if (
            linear_accel >= self.cmd_linear_accel_warn_threshold
            or angular_accel >= self.cmd_angular_accel_warn_threshold
        ):
            self.cmd_roughness_events += 1

    def _update_amcl_covariance_metrics(self, covariance):
        if covariance is None or len(covariance) < 36:
            return

        x_var = max(0.0, float(covariance[0]))
        y_var = max(0.0, float(covariance[7]))
        yaw_var = max(0.0, float(covariance[35]))
        xy_stddev = math.sqrt(max(x_var, y_var))
        yaw_stddev = math.sqrt(yaw_var)
        self.amcl_final_xy_stddev = xy_stddev
        self.amcl_final_yaw_stddev = yaw_stddev
        self.amcl_max_xy_stddev = self._max_optional(self.amcl_max_xy_stddev, xy_stddev)
        self.amcl_max_yaw_stddev = self._max_optional(self.amcl_max_yaw_stddev, yaw_stddev)

    def _trim_pose_history(self, now):
        keep_after = now - self.stuck_window
        while self.pose_history and self.pose_history[0][0] < keep_after:
            self.pose_history.pop(0)

    def _distance(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _yaw_from_quaternion(self, quat):
        x = float(quat.x)
        y = float(quat.y)
        z = float(quat.z)
        w = float(quat.w)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _goal_path_efficiency(self):
        if self.goal_direct_distance is None or self.goal_direct_distance < 0.1:
            return None
        if self.goal_path_distance <= 0.0:
            return None
        return min(1.0, self.goal_direct_distance / self.goal_path_distance)

    def _goal_elapsed_seconds(self):
        if self.goal_reached_at is None or self.latest_goal_time is None:
            return None
        return max(0.0, self.goal_reached_at - self.latest_goal_time)

    def _min_optional(self, current, value):
        if current is None:
            return value
        return min(current, value)

    def _max_optional(self, current, value):
        if current is None:
            return value
        return max(current, value)

    def _round_optional(self, value):
        return None if value is None else round(value, 3)

    def _format_optional(self, value):
        return "none" if value is None else "%.2f" % value


def main():
    rclpy.init()
    node = NavTestMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
