import math
from dataclasses import dataclass


LEFT = 1
RIGHT = -1


@dataclass(frozen=True)
class SectorStats:
    samples: int
    warning_count: int
    min_distance: float
    mean_distance: float

    @property
    def warning_ratio(self):
        if self.samples <= 0:
            return 0.0
        return float(self.warning_count) / float(self.samples)


@dataclass(frozen=True)
class AvoidanceSectors:
    front: SectorStats
    left: SectorStats
    right: SectorStats


@dataclass(frozen=True)
class AvoidanceDecision:
    linear_x: float
    angular_z: float
    state: str
    turn_direction: int
    emergency: bool
    message: str


def clamp(value, low, high):
    return max(low, min(high, value))


def normalize_angle_deg(angle):
    while angle > 180.0:
        angle -= 360.0
    while angle <= -180.0:
        angle += 360.0
    return angle


def is_valid_distance(distance):
    return distance is not None and math.isfinite(distance) and distance > 0.0


def _empty_stats():
    return SectorStats(samples=0, warning_count=0, min_distance=math.inf, mean_distance=math.inf)


def _stats(distances, response_dist, warning_factor):
    valid = [float(distance) for distance in distances if is_valid_distance(distance)]
    if not valid:
        return _empty_stats()

    warning_limit = response_dist * warning_factor
    warning_count = sum(1 for distance in valid if distance <= warning_limit)
    return SectorStats(
        samples=len(valid),
        warning_count=warning_count,
        min_distance=min(valid),
        mean_distance=sum(valid) / len(valid),
    )


def _sector_buckets(ranges, angles_deg, layout, laser_angle):
    front = []
    left = []
    right = []

    for distance, raw_angle in zip(ranges, angles_deg):
        angle = normalize_angle_deg(raw_angle)
        if layout == "rear_front":
            if abs(angle) > 160.0:
                front.append(distance)
            elif 160.0 > angle > 180.0 - laser_angle:
                right.append(distance)
            elif -160.0 < angle < laser_angle - 180.0:
                left.append(distance)
        elif layout == "front_zero":
            if abs(angle) < 10.0:
                front.append(distance)
            elif -10.0 > angle > -10.0 - laser_angle:
                right.append(distance)
            elif 10.0 + laser_angle > angle > 10.0:
                left.append(distance)
        else:
            raise ValueError("unknown laser avoidance sector layout: %s" % layout)

    return front, left, right


def scan_to_sectors(ranges, angles_deg, layout, laser_angle, response_dist, warning_factor=1.5):
    front, left, right = _sector_buckets(ranges, angles_deg, layout, laser_angle)
    return AvoidanceSectors(
        front=_stats(front, response_dist, warning_factor),
        left=_stats(left, response_dist, warning_factor),
        right=_stats(right, response_dist, warning_factor),
    )


def side_clearance_score(stats, slow_distance):
    if stats.samples <= 0:
        return 1.0
    clearance = slow_distance if math.isinf(stats.min_distance) else min(stats.min_distance, slow_distance)
    clearance_score = clearance / slow_distance
    return clearance_score - stats.warning_ratio


def choose_turn_direction(left_stats, right_stats, slow_distance, last_turn_direction=LEFT, hysteresis=0.08):
    left_score = side_clearance_score(left_stats, slow_distance)
    right_score = side_clearance_score(right_stats, slow_distance)
    if abs(left_score - right_score) <= hysteresis:
        return last_turn_direction
    if left_score > right_score:
        return LEFT
    return RIGHT


def adaptive_linear_speed(base_linear, clearance, response_dist, slow_distance, min_linear):
    if base_linear <= 0.0:
        return 0.0
    if not math.isfinite(clearance):
        return base_linear
    if clearance <= response_dist:
        return 0.0
    if clearance >= slow_distance:
        return base_linear
    scale = (clearance - response_dist) / max(slow_distance - response_dist, 0.001)
    return min_linear + (base_linear - min_linear) * clamp(scale, 0.0, 1.0)


def decide_avoidance_command(
    sectors,
    base_linear,
    base_angular,
    response_dist,
    warning_count=10,
    last_turn_direction=LEFT,
    min_linear=0.04,
    slow_distance_factor=2.2,
    turn_hysteresis=0.08,
):
    slow_distance = max(response_dist * slow_distance_factor, response_dist + 0.05)
    if sectors.front.samples <= 0:
        return AvoidanceDecision(
            linear_x=0.0,
            angular_z=0.0,
            state="scan_unreliable",
            turn_direction=last_turn_direction,
            emergency=True,
            message="front scan unreliable, stop",
        )

    front_blocked = sectors.front.warning_count > warning_count
    left_blocked = sectors.left.warning_count > warning_count
    right_blocked = sectors.right.warning_count > warning_count
    emergency = sectors.front.min_distance <= response_dist

    if front_blocked:
        turn_direction = choose_turn_direction(
            sectors.left,
            sectors.right,
            slow_distance,
            last_turn_direction=last_turn_direction,
            hysteresis=turn_hysteresis,
        )
        linear_x = 0.0 if emergency else min_linear
        angular_z = base_angular * turn_direction
        direction_text = "left" if turn_direction == LEFT else "right"
        return AvoidanceDecision(
            linear_x=linear_x,
            angular_z=angular_z,
            state="front_blocked",
            turn_direction=turn_direction,
            emergency=emergency,
            message="front obstacle, turn %s" % direction_text,
        )

    if left_blocked and right_blocked:
        turn_direction = choose_turn_direction(
            sectors.left,
            sectors.right,
            slow_distance,
            last_turn_direction=last_turn_direction,
            hysteresis=turn_hysteresis,
        )
        return AvoidanceDecision(
            linear_x=min(base_linear * 0.45, adaptive_linear_speed(base_linear, sectors.front.min_distance, response_dist, slow_distance, min_linear)),
            angular_z=base_angular * 0.55 * turn_direction,
            state="side_corridor",
            turn_direction=turn_direction,
            emergency=False,
            message="side obstacles, bias to clearer side",
        )

    if left_blocked:
        return AvoidanceDecision(
            linear_x=min(base_linear * 0.65, adaptive_linear_speed(base_linear, sectors.front.min_distance, response_dist, slow_distance, min_linear)),
            angular_z=-base_angular * 0.55,
            state="left_blocked",
            turn_direction=RIGHT,
            emergency=False,
            message="left obstacle, steer right",
        )

    if right_blocked:
        return AvoidanceDecision(
            linear_x=min(base_linear * 0.65, adaptive_linear_speed(base_linear, sectors.front.min_distance, response_dist, slow_distance, min_linear)),
            angular_z=base_angular * 0.55,
            state="right_blocked",
            turn_direction=LEFT,
            emergency=False,
            message="right obstacle, steer left",
        )

    return AvoidanceDecision(
        linear_x=adaptive_linear_speed(base_linear, sectors.front.min_distance, response_dist, slow_distance, min_linear),
        angular_z=0.0,
        state="clear",
        turn_direction=last_turn_direction,
        emergency=False,
        message="clear, adaptive forward",
    )


def smooth_command(previous, target, smooth_factor, emergency=False):
    prev_linear, prev_angular = previous
    target_linear, target_angular = target
    alpha = clamp(smooth_factor, 0.0, 1.0)
    if emergency and target_linear < prev_linear:
        linear_alpha = max(alpha, 0.75)
    else:
        linear_alpha = alpha

    return (
        prev_linear + (target_linear - prev_linear) * linear_alpha,
        prev_angular + (target_angular - prev_angular) * alpha,
    )
