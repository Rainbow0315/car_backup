import math
from dataclasses import dataclass


def clamp(value, low, high):
    return max(low, min(high, value))


def is_valid_distance(distance):
    return distance is not None and math.isfinite(distance) and distance > 0.0


def normalize_angle_deg(angle):
    while angle > 180.0:
        angle -= 360.0
    while angle <= -180.0:
        angle += 360.0
    return angle


def tracker_error_deg(angle_deg, layout):
    angle = normalize_angle_deg(angle_deg)
    if layout == "rear_front":
        if angle >= 0.0:
            return angle - 180.0
        return angle + 180.0
    if layout == "front_zero":
        return -angle
    raise ValueError("unknown laser tracker layout: %s" % layout)


@dataclass(frozen=True)
class TrackerTarget:
    distance: float
    angle_deg: float
    error_deg: float
    score: float


@dataclass(frozen=True)
class TrackerDecision:
    linear_x: float
    angular_z: float
    state: str
    target: TrackerTarget
    lost_frames: int
    message: str


class SmoothPID:
    def __init__(
        self,
        kp,
        ki=0.0,
        kd=0.0,
        output_limit=1.0,
        integral_limit=0.3,
        derivative_alpha=0.35,
        deadband=0.0,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = abs(output_limit)
        self.integral_limit = abs(integral_limit)
        self.derivative_alpha = clamp(derivative_alpha, 0.0, 1.0)
        self.deadband = abs(deadband)
        self.integral = 0.0
        self.prev_error = None
        self.filtered_derivative = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_error = None
        self.filtered_derivative = 0.0

    def update(self, error, dt):
        if abs(error) <= self.deadband:
            error = 0.0
        dt = max(float(dt), 0.001)
        self.integral = clamp(
            self.integral + error * dt,
            -self.integral_limit,
            self.integral_limit,
        )
        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt
        self.filtered_derivative = (
            self.derivative_alpha * derivative
            + (1.0 - self.derivative_alpha) * self.filtered_derivative
        )
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * self.filtered_derivative
        return clamp(output, -self.output_limit, self.output_limit)


def smooth_value(previous, target, smooth_factor):
    alpha = clamp(smooth_factor, 0.0, 1.0)
    return previous + (target - previous) * alpha


def _candidate_score(distance, error_deg, response_dist, last_error_deg=None):
    distance_error = abs(distance - response_dist)
    angle_penalty = abs(error_deg) / 90.0
    continuity_penalty = 0.0
    if last_error_deg is not None:
        continuity_penalty = abs(error_deg - last_error_deg) / 90.0
    return distance_error + angle_penalty * 0.35 + continuity_penalty * 0.55


def select_target(
    ranges,
    angles_deg,
    layout,
    search_angle,
    response_dist,
    min_distance=0.12,
    max_distance=None,
    last_error_deg=None,
    recapture_angle=None,
):
    if max_distance is None:
        max_distance = response_dist + 0.65

    candidates = []
    for distance, angle in zip(ranges, angles_deg):
        if not is_valid_distance(distance):
            continue
        distance = float(distance)
        if distance < min_distance or distance > max_distance:
            continue
        error_deg = tracker_error_deg(angle, layout)
        if abs(error_deg) > search_angle:
            continue
        if recapture_angle is not None and last_error_deg is not None:
            if abs(error_deg - last_error_deg) > recapture_angle:
                continue
        score = _candidate_score(distance, error_deg, response_dist, last_error_deg)
        candidates.append(TrackerTarget(distance, normalize_angle_deg(angle), error_deg, score))

    if not candidates:
        return None
    return min(candidates, key=lambda item: item.score)


class LaserTrackerController:
    def __init__(
        self,
        layout,
        response_dist=0.55,
        max_linear=0.5,
        max_angular=1.0,
        search_angle=24.0,
        recapture_angle=42.0,
        recapture_frames=15,
        linear_deadband=0.04,
        angular_deadband_deg=2.0,
        command_smooth=0.35,
        min_distance=0.12,
        max_distance=None,
        recapture_angular=0.22,
    ):
        self.layout = layout
        self.response_dist = response_dist
        self.max_linear = abs(max_linear)
        self.max_angular = abs(max_angular)
        self.search_angle = search_angle
        self.recapture_angle = recapture_angle
        self.recapture_frames = int(recapture_frames)
        self.command_smooth = command_smooth
        self.min_distance = min_distance
        self.max_distance = max_distance
        self.recapture_angular = abs(recapture_angular)
        self.linear_pid = SmoothPID(
            kp=1.15,
            ki=0.0,
            kd=0.12,
            output_limit=self.max_linear,
            integral_limit=0.2,
            derivative_alpha=0.25,
            deadband=linear_deadband,
        )
        self.angular_pid = SmoothPID(
            kp=0.028,
            ki=0.0,
            kd=0.004,
            output_limit=self.max_angular,
            integral_limit=0.15,
            derivative_alpha=0.2,
            deadband=angular_deadband_deg,
        )
        self.last_error_deg = None
        self.last_direction = 1.0
        self.lost_frames = 0
        self.last_linear = 0.0
        self.last_angular = 0.0

    def update_config(
        self,
        response_dist=None,
        max_linear=None,
        max_angular=None,
        search_angle=None,
        recapture_angle=None,
        recapture_frames=None,
        command_smooth=None,
        min_distance=None,
        max_distance=None,
        recapture_angular=None,
    ):
        if response_dist is not None:
            self.response_dist = response_dist
        if max_linear is not None:
            self.max_linear = abs(max_linear)
            self.linear_pid.output_limit = self.max_linear
        if max_angular is not None:
            self.max_angular = abs(max_angular)
            self.angular_pid.output_limit = self.max_angular
        if search_angle is not None:
            self.search_angle = search_angle
        if recapture_angle is not None:
            self.recapture_angle = recapture_angle
        if recapture_frames is not None:
            self.recapture_frames = int(recapture_frames)
        if command_smooth is not None:
            self.command_smooth = command_smooth
        if min_distance is not None:
            self.min_distance = min_distance
        if max_distance is not None:
            self.max_distance = max_distance
        if recapture_angular is not None:
            self.recapture_angular = abs(recapture_angular)

    def reset(self):
        self.linear_pid.reset()
        self.angular_pid.reset()
        self.last_error_deg = None
        self.last_direction = 1.0
        self.lost_frames = 0
        self.last_linear = 0.0
        self.last_angular = 0.0

    def _target_for_scan(self, ranges, angles_deg):
        target = select_target(
            ranges,
            angles_deg,
            self.layout,
            self.search_angle,
            self.response_dist,
            min_distance=self.min_distance,
            max_distance=self.max_distance,
        )
        if target is not None:
            return target
        if self.last_error_deg is None or self.lost_frames >= self.recapture_frames:
            return None
        return select_target(
            ranges,
            angles_deg,
            self.layout,
            max(self.search_angle, self.recapture_angle),
            self.response_dist,
            min_distance=self.min_distance,
            max_distance=self.max_distance,
            last_error_deg=self.last_error_deg,
            recapture_angle=self.recapture_angle,
        )

    def compute(self, ranges, angles_deg, dt=0.05):
        target = self._target_for_scan(ranges, angles_deg)
        if target is None:
            self.linear_pid.reset()
            self.angular_pid.reset()
            self.lost_frames += 1
            if self.last_error_deg is not None and self.lost_frames <= self.recapture_frames:
                angular = self.recapture_angular * self.last_direction
                linear = 0.0
                state = "recapture"
                message = "target lost, rotate toward last target"
            else:
                angular = 0.0
                linear = 0.0
                state = "lost"
                message = "target lost, stop"
            self.last_linear = smooth_value(self.last_linear, linear, max(self.command_smooth, 0.65))
            self.last_angular = smooth_value(self.last_angular, angular, self.command_smooth)
            return TrackerDecision(
                linear_x=self.last_linear,
                angular_z=self.last_angular,
                state=state,
                target=None,
                lost_frames=self.lost_frames,
                message=message,
            )

        self.lost_frames = 0
        self.last_error_deg = target.error_deg
        if abs(target.error_deg) > 0.001:
            self.last_direction = 1.0 if target.error_deg > 0.0 else -1.0

        linear_error = target.distance - self.response_dist
        target_linear = self.linear_pid.update(linear_error, dt)
        target_angular = self.angular_pid.update(target.error_deg, dt)

        self.last_linear = smooth_value(self.last_linear, target_linear, self.command_smooth)
        self.last_angular = smooth_value(self.last_angular, target_angular, self.command_smooth)
        return TrackerDecision(
            linear_x=self.last_linear,
            angular_z=self.last_angular,
            state="track",
            target=target,
            lost_frames=0,
            message="tracking target",
        )
