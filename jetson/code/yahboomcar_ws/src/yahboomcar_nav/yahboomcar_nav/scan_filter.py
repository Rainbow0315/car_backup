#!/usr/bin/env python
# coding:utf-8
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class scan_compression(Node):
    def __init__(self,name):
        super().__init__(name)
        self.declare_parameter("multiple", 2)
        self.declare_parameter("queue_depth", 10)
        self.multiple = max(1, self.get_parameter("multiple").value)
        self.queue_depth = max(1, self.get_parameter("queue_depth").value)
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
        laser_scan.ranges = data.ranges[::self.multiple]
        if data.intensities:
            laser_scan.intensities = data.intensities[::self.multiple]
        if laser_scan.ranges:
            laser_scan.angle_max = laser_scan.angle_min + laser_scan.angle_increment * (len(laser_scan.ranges) - 1)
        else:
            laser_scan.angle_max = data.angle_max
        self.pub.publish(laser_scan)

def main():
    rclpy.init()
    scan_cp = scan_compression("scan_dilute")
    rclpy.spin(scan_cp)
    scan_cp.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
