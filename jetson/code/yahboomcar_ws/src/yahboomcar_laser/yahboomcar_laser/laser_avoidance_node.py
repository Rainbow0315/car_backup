import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from yahboomcar_laser.avoidance_controller import (
    LEFT,
    decide_avoidance_command,
    scan_to_sectors,
    smooth_command,
)
from yahboomcar_laser.common import SinglePID


RAD2DEG = 180.0 / math.pi


class LaserAvoidanceNode(Node):
    def __init__(self, name, sector_layout):
        super().__init__(name)
        self.sector_layout = sector_layout
        self.sub_laser = self.create_subscription(LaserScan, "/scan", self.registerScan, 1)
        self.sub_JoyState = self.create_subscription(Bool, "/JoyState", self.JoyStateCallback, 1)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 1)

        self.declare_parameter("linear", 0.5)
        self.declare_parameter("angular", 1.0)
        self.declare_parameter("LaserAngle", 40.0)
        self.declare_parameter("ResponseDist", 0.55)
        self.declare_parameter("Switch", False)
        self.declare_parameter("WarningCount", 10)
        self.declare_parameter("MinLinear", 0.04)
        self.declare_parameter("SlowDistanceFactor", 2.2)
        self.declare_parameter("SmoothFactor", 0.35)
        self.declare_parameter("TurnHysteresis", 0.08)
        self.declare_parameter("Debug", False)

        self.Right_warning = 0
        self.Left_warning = 0
        self.front_warning = 0
        self.Joy_active = False
        self.Moving = False
        self.last_turn_direction = LEFT
        self.last_command = (0.0, 0.0)
        self.ros_ctrl = SinglePID()

        self.on_timer()
        self.timer = self.create_timer(0.05, self.on_timer)

    def on_timer(self):
        self.Switch = self.get_parameter("Switch").get_parameter_value().bool_value
        self.angular = self.get_parameter("angular").get_parameter_value().double_value
        self.linear = self.get_parameter("linear").get_parameter_value().double_value
        self.LaserAngle = self.get_parameter("LaserAngle").get_parameter_value().double_value
        self.ResponseDist = self.get_parameter("ResponseDist").get_parameter_value().double_value
        self.WarningCount = self.get_parameter("WarningCount").get_parameter_value().integer_value
        self.MinLinear = self.get_parameter("MinLinear").get_parameter_value().double_value
        self.SlowDistanceFactor = self.get_parameter("SlowDistanceFactor").get_parameter_value().double_value
        self.SmoothFactor = self.get_parameter("SmoothFactor").get_parameter_value().double_value
        self.TurnHysteresis = self.get_parameter("TurnHysteresis").get_parameter_value().double_value
        self.Debug = self.get_parameter("Debug").get_parameter_value().bool_value

    def JoyStateCallback(self, msg):
        if not isinstance(msg, Bool):
            return
        self.Joy_active = msg.data

    def _publish_stop_once(self):
        if self.Moving:
            self.pub_vel.publish(Twist())
            self.Moving = False
            self.last_command = (0.0, 0.0)

    def _publish_command(self, linear_x, angular_z):
        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.pub_vel.publish(twist)
        self.Moving = abs(linear_x) > 0.001 or abs(angular_z) > 0.001

    def _angles_deg(self, scan_data, count):
        return [
            (scan_data.angle_min + scan_data.angle_increment * index) * RAD2DEG
            for index in range(count)
        ]

    def registerScan(self, scan_data):
        if not isinstance(scan_data, LaserScan):
            return

        if self.Joy_active or self.Switch:
            self._publish_stop_once()
            return

        ranges = np.array(scan_data.ranges, dtype=float)
        angles_deg = self._angles_deg(scan_data, len(ranges))
        sectors = scan_to_sectors(
            ranges,
            angles_deg,
            self.sector_layout,
            self.LaserAngle,
            self.ResponseDist,
        )

        self.front_warning = sectors.front.warning_count
        self.Left_warning = sectors.left.warning_count
        self.Right_warning = sectors.right.warning_count

        decision = decide_avoidance_command(
            sectors,
            self.linear,
            self.angular,
            self.ResponseDist,
            warning_count=self.WarningCount,
            last_turn_direction=self.last_turn_direction,
            min_linear=self.MinLinear,
            slow_distance_factor=self.SlowDistanceFactor,
            turn_hysteresis=self.TurnHysteresis,
        )
        linear_x, angular_z = smooth_command(
            self.last_command,
            (decision.linear_x, decision.angular_z),
            self.SmoothFactor,
            emergency=decision.emergency,
        )
        self.last_command = (linear_x, angular_z)
        self.last_turn_direction = decision.turn_direction
        self._publish_command(linear_x, angular_z)

        if self.Debug:
            self.get_logger().info(
                "%s | front=%d left=%d right=%d cmd=(%.3f, %.3f)"
                % (
                    decision.message,
                    self.front_warning,
                    self.Left_warning,
                    self.Right_warning,
                    linear_x,
                    angular_z,
                )
            )


def run_node(sector_layout):
    rclpy.init()
    laser_avoid = LaserAvoidanceNode("laser_Avoidance_a1", sector_layout)
    try:
        rclpy.spin(laser_avoid)
    except KeyboardInterrupt:
        pass
    finally:
        laser_avoid.pub_vel.publish(Twist())
        laser_avoid.destroy_node()
        rclpy.shutdown()


def main_rear_front():
    run_node("rear_front")


def main_front_zero():
    run_node("front_zero")
