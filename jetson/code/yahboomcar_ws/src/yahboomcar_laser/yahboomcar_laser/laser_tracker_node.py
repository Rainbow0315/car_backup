import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from yahboomcar_laser.laser_tracker_controller import LaserTrackerController


RAD2DEG = 180.0 / math.pi


class LaserTrackerNode(Node):
    def __init__(self, name, layout):
        super().__init__(name)
        self.layout = layout
        self.sub_laser = self.create_subscription(LaserScan, "/scan", self.registerScan, 1)
        self.sub_JoyState = self.create_subscription(Bool, "/JoyState", self.JoyStateCallback, 1)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 1)

        self.declare_parameter("linear", 0.35)
        self.declare_parameter("angular", 0.85)
        self.declare_parameter("LaserAngle", 24.0)
        self.declare_parameter("ResponseDist", 0.55)
        self.declare_parameter("Switch", False)
        self.declare_parameter("TargetMinDist", 0.12)
        self.declare_parameter("TargetMaxDist", 1.2)
        self.declare_parameter("RecaptureAngle", 42.0)
        self.declare_parameter("RecaptureFrames", 15)
        self.declare_parameter("RecaptureAngular", 0.22)
        self.declare_parameter("CommandSmooth", 0.35)
        self.declare_parameter("Debug", False)

        self.Joy_active = False
        self.Moving = False
        self.last_scan_time = None
        self.controller = LaserTrackerController(layout=self.layout)

        self.on_timer()
        self.timer = self.create_timer(0.05, self.on_timer)

    def on_timer(self):
        self.Switch = self.get_parameter("Switch").get_parameter_value().bool_value
        self.linear = self.get_parameter("linear").get_parameter_value().double_value
        self.angular = self.get_parameter("angular").get_parameter_value().double_value
        self.LaserAngle = self.get_parameter("LaserAngle").get_parameter_value().double_value
        self.ResponseDist = self.get_parameter("ResponseDist").get_parameter_value().double_value
        self.TargetMinDist = self.get_parameter("TargetMinDist").get_parameter_value().double_value
        self.TargetMaxDist = self.get_parameter("TargetMaxDist").get_parameter_value().double_value
        self.RecaptureAngle = self.get_parameter("RecaptureAngle").get_parameter_value().double_value
        self.RecaptureFrames = self.get_parameter("RecaptureFrames").get_parameter_value().integer_value
        self.RecaptureAngular = self.get_parameter("RecaptureAngular").get_parameter_value().double_value
        self.CommandSmooth = self.get_parameter("CommandSmooth").get_parameter_value().double_value
        self.Debug = self.get_parameter("Debug").get_parameter_value().bool_value

        self.controller.update_config(
            response_dist=self.ResponseDist,
            max_linear=self.linear,
            max_angular=self.angular,
            search_angle=self.LaserAngle,
            recapture_angle=self.RecaptureAngle,
            recapture_frames=self.RecaptureFrames,
            command_smooth=self.CommandSmooth,
            min_distance=self.TargetMinDist,
            max_distance=self.TargetMaxDist,
            recapture_angular=self.RecaptureAngular,
        )

    def JoyStateCallback(self, msg):
        if not isinstance(msg, Bool):
            return
        self.Joy_active = msg.data

    def _angles_deg(self, scan_data, count):
        return [
            (scan_data.angle_min + scan_data.angle_increment * index) * RAD2DEG
            for index in range(count)
        ]

    def _publish_stop_once(self):
        if self.Moving:
            self.pub_vel.publish(Twist())
            self.Moving = False
        self.controller.reset()

    def _publish_command(self, linear_x, angular_z):
        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.pub_vel.publish(twist)
        self.Moving = abs(linear_x) > 0.001 or abs(angular_z) > 0.001

    def registerScan(self, scan_data):
        if not isinstance(scan_data, LaserScan):
            return

        if self.Joy_active or self.Switch:
            self._publish_stop_once()
            return

        now = time.monotonic()
        if self.last_scan_time is None:
            dt = 0.05
        else:
            dt = min(max(now - self.last_scan_time, 0.01), 0.2)
        self.last_scan_time = now

        ranges = np.array(scan_data.ranges, dtype=float)
        decision = self.controller.compute(
            ranges,
            self._angles_deg(scan_data, len(ranges)),
            dt=dt,
        )
        self._publish_command(decision.linear_x, decision.angular_z)

        if self.Debug:
            if decision.target is None:
                target_text = "target=None"
            else:
                target_text = "target=(dist=%.2f,error=%.1f)" % (
                    decision.target.distance,
                    decision.target.error_deg,
                )
            self.get_logger().info(
                "%s | state=%s lost=%d %s cmd=(%.3f, %.3f)"
                % (
                    decision.message,
                    decision.state,
                    decision.lost_frames,
                    target_text,
                    decision.linear_x,
                    decision.angular_z,
                )
            )


def run_node(layout):
    rclpy.init()
    laser_tracker = LaserTrackerNode("laser_Tracker", layout)
    try:
        rclpy.spin(laser_tracker)
    except KeyboardInterrupt:
        pass
    finally:
        laser_tracker.pub_vel.publish(Twist())
        laser_tracker.destroy_node()
        rclpy.shutdown()


def main_rear_front():
    run_node("rear_front")


def main_front_zero():
    run_node("front_zero")
