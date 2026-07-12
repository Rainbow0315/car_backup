#!/usr/bin/env python
# coding:utf-8
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class scan_compression(Node):
    def __init__(self,name):
        super().__init__(name)
        self.declare_parameter("multiple", 2)
        self.declare_parameter("queue_depth", 10)
        self.declare_parameter("min_valid_range", 0.08)
        self.declare_parameter("max_valid_range", 0.0)
        self.declare_parameter("jump_threshold", 0.0)
        self.declare_parameter("masked_ranges", "")
        self.multiple = max(1, self.get_parameter("multiple").value)
        self.queue_depth = max(1, self.get_parameter("queue_depth").value)
        self.min_valid_range = max(0.0, self.get_parameter("min_valid_range").value)
        self.max_valid_range = max(0.0, self.get_parameter("max_valid_range").value)
        self.jump_threshold = max(0.0, self.get_parameter("jump_threshold").value)
        self.masked_ranges = self._parse_masked_ranges(self.get_parameter("masked_ranges").value)
        self.pub = self.create_publisher(LaserScan, "/downsampled_scan", self.queue_depth)
        self.laserSub = self.create_subscription(LaserScan,"/scan", self.laserCallback, self.queue_depth)

    def laserCallback(self, data):
        # self.get_logger().info("laserCallback")
        if not isinstance(data, LaserScan): return
        laser_scan = LaserScan()
        laser_scan.header = data.header
        laser_scan.angle_increment = data.angle_increment * self.multiple
        laser_scan.time_increment = data.time_increment * self.multiple
        laser_scan.scan_time = data.scan_time
        laser_scan.angle_min = data.angle_min
        laser_scan.range_min = data.range_min
        laser_scan.range_max = data.range_max
        max_valid_range = min(self.max_valid_range, data.range_max) if self.max_valid_range else data.range_max
        min_valid_range = max(self.min_valid_range, data.range_min)
        sampled_ranges = data.ranges[::self.multiple]
        laser_scan.ranges = self._filter_ranges(
            sampled_ranges,
            laser_scan.angle_min,
            laser_scan.angle_increment,
            min_valid_range,
            max_valid_range,
        )
        if data.intensities:
            laser_scan.intensities = data.intensities[::self.multiple]
        if laser_scan.ranges:
            laser_scan.angle_max = laser_scan.angle_min + laser_scan.angle_increment * (len(laser_scan.ranges) - 1)
        else:
            laser_scan.angle_max = data.angle_max
        self.pub.publish(laser_scan)

    def _filter_range(self, scan_range, min_valid_range, max_valid_range):
        if not math.isfinite(scan_range):
            return float("inf")
        if scan_range < min_valid_range or scan_range > max_valid_range:
            return float("inf")
        return scan_range

    def _filter_ranges(self, ranges, angle_min, angle_increment, min_valid_range, max_valid_range):
        filtered_ranges = [
            self._filter_range(scan_range, min_valid_range, max_valid_range)
            for scan_range in ranges
        ]

        if self.masked_ranges:
            for i in range(len(filtered_ranges)):
                angle = angle_min + angle_increment * i
                if self._is_masked(angle):
                    filtered_ranges[i] = float("inf")

        if self.jump_threshold > 0.0 and len(filtered_ranges) >= 3:
            filtered_ranges = self._filter_isolated_jumps(filtered_ranges)

        return filtered_ranges

    def _filter_isolated_jumps(self, ranges):
        filtered_ranges = list(ranges)
        for i in range(1, len(ranges) - 1):
            current = ranges[i]
            previous_range = ranges[i - 1]
            next_range = ranges[i + 1]
            if not all(math.isfinite(value) for value in (previous_range, current, next_range)):
                continue
            if abs(current - previous_range) > self.jump_threshold and abs(current - next_range) > self.jump_threshold:
                filtered_ranges[i] = float("inf")
        return filtered_ranges

    def _is_masked(self, angle):
        for start_angle, end_angle in self.masked_ranges:
            if start_angle <= angle <= end_angle:
                return True
        return False

    def _parse_masked_ranges(self, value):
        masked_ranges = []
        for raw_range in str(value).split(","):
            raw_range = raw_range.strip()
            if not raw_range:
                continue
            try:
                start_angle, end_angle = [float(item.strip()) for item in raw_range.split(":")]
            except ValueError:
                self.get_logger().warning("Ignoring invalid masked range: %s" % raw_range)
                continue
            if start_angle > end_angle:
                start_angle, end_angle = end_angle, start_angle
            masked_ranges.append((start_angle, end_angle))
        return masked_ranges

def main():
    rclpy.init()
    scan_cp = scan_compression("scan_dilute")
    rclpy.spin(scan_cp)
    scan_cp.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
