import math

from yahboomcar_laser.avoidance_controller import (
    AvoidanceSectors,
    LEFT,
    RIGHT,
    SectorStats,
    decide_avoidance_command,
    scan_to_sectors,
    smooth_command,
)


def stats(samples=20, warning_count=0, min_distance=2.0):
    return SectorStats(
        samples=samples,
        warning_count=warning_count,
        min_distance=min_distance,
        mean_distance=min_distance,
    )


def test_front_obstacle_turns_toward_clearer_left_side():
    sectors = AvoidanceSectors(
        front=stats(warning_count=18, min_distance=0.35),
        left=stats(warning_count=0, min_distance=1.2),
        right=stats(warning_count=18, min_distance=0.3),
    )

    decision = decide_avoidance_command(sectors, 0.5, 1.0, 0.55, warning_count=10)

    assert decision.turn_direction == LEFT
    assert decision.angular_z > 0.0
    assert decision.linear_x == 0.0
    assert decision.emergency is True


def test_front_obstacle_turns_toward_clearer_right_side():
    sectors = AvoidanceSectors(
        front=stats(warning_count=18, min_distance=0.7),
        left=stats(warning_count=18, min_distance=0.3),
        right=stats(warning_count=0, min_distance=1.3),
    )

    decision = decide_avoidance_command(sectors, 0.5, 1.0, 0.55, warning_count=10)

    assert decision.turn_direction == RIGHT
    assert decision.angular_z < 0.0
    assert 0.0 < decision.linear_x < 0.5


def test_near_front_obstacle_adapts_forward_speed_before_hard_avoidance():
    sectors = AvoidanceSectors(
        front=stats(warning_count=0, min_distance=0.8),
        left=stats(warning_count=0, min_distance=2.0),
        right=stats(warning_count=0, min_distance=2.0),
    )

    decision = decide_avoidance_command(
        sectors,
        0.5,
        1.0,
        0.55,
        warning_count=10,
        min_linear=0.05,
        slow_distance_factor=2.2,
    )

    assert 0.05 < decision.linear_x < 0.5
    assert decision.angular_z == 0.0
    assert decision.state == "clear"


def test_smoothing_reduces_command_jump_but_brakes_quickly_in_emergency():
    normal = smooth_command((0.5, 0.0), (0.0, 1.0), 0.35, emergency=False)
    emergency = smooth_command((0.5, 0.0), (0.0, 1.0), 0.35, emergency=True)

    assert normal[0] > emergency[0]
    assert normal[1] == emergency[1]
    assert math.isclose(normal[1], 0.35)


def test_scan_to_sectors_ignores_invalid_ranges():
    ranges = [math.inf, 0.4, float("nan"), 1.5, 0.3]
    angles = [-5.0, 0.0, 5.0, 25.0, -25.0]

    sectors = scan_to_sectors(
        ranges,
        angles,
        layout="front_zero",
        laser_angle=40.0,
        response_dist=0.55,
    )

    assert sectors.front.samples == 1
    assert sectors.front.warning_count == 1
    assert sectors.left.samples == 1
    assert sectors.right.samples == 1


def test_unreliable_front_scan_stops_instead_of_driving_blind():
    sectors = AvoidanceSectors(
        front=stats(samples=0, warning_count=0, min_distance=math.inf),
        left=stats(warning_count=0, min_distance=2.0),
        right=stats(warning_count=0, min_distance=2.0),
    )

    decision = decide_avoidance_command(sectors, 0.5, 1.0, 0.55)

    assert decision.state == "scan_unreliable"
    assert decision.linear_x == 0.0
    assert decision.angular_z == 0.0
    assert decision.emergency is True
