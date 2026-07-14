import math

from yahboomcar_laser.laser_tracker_controller import (
    LaserTrackerController,
    SmoothPID,
    select_target,
    tracker_error_deg,
)


def test_rear_front_tracker_uses_narrow_search_angle_to_ignore_side_clutter():
    ranges = [0.45, 0.7, 0.52]
    angles = [-145.0, -172.0, 145.0]

    target = select_target(
        ranges,
        angles,
        layout="rear_front",
        search_angle=20.0,
        response_dist=0.55,
        min_distance=0.12,
        max_distance=1.2,
    )

    assert target is not None
    assert target.angle_deg == -172.0
    assert abs(target.error_deg) == 8.0


def test_smooth_pid_deadband_reduces_small_jitter():
    pid = SmoothPID(kp=1.0, kd=0.2, output_limit=1.0, deadband=0.05)

    assert pid.update(0.03, 0.05) == 0.0


def test_tracker_deadband_holds_position_when_target_is_centered():
    controller = LaserTrackerController(
        layout="rear_front",
        response_dist=0.55,
        search_angle=20.0,
        command_smooth=1.0,
    )

    decision = controller.compute([0.56], [-180.0], dt=0.05)

    assert decision.state == "track"
    assert abs(decision.linear_x) < 0.001
    assert abs(decision.angular_z) < 0.001


def test_lost_target_enters_recapture_then_stops_after_timeout():
    controller = LaserTrackerController(
        layout="rear_front",
        response_dist=0.55,
        search_angle=24.0,
        recapture_frames=2,
        recapture_angular=0.2,
        command_smooth=1.0,
    )

    tracking = controller.compute([0.6], [-165.0], dt=0.05)
    first_lost = controller.compute([], [], dt=0.05)
    second_lost = controller.compute([], [], dt=0.05)
    timed_out = controller.compute([], [], dt=0.05)

    assert tracking.state == "track"
    assert first_lost.state == "recapture"
    assert second_lost.state == "recapture"
    assert first_lost.angular_z > 0.0
    assert timed_out.state == "lost"
    assert timed_out.angular_z == 0.0


def test_recapture_can_relock_near_last_target_outside_normal_search_angle():
    controller = LaserTrackerController(
        layout="rear_front",
        response_dist=0.55,
        search_angle=18.0,
        recapture_angle=30.0,
        command_smooth=1.0,
    )

    controller.compute([0.6], [-165.0], dt=0.05)
    decision = controller.compute([0.58], [-150.0], dt=0.05)

    assert decision.state == "track"
    assert decision.target is not None
    assert math.isclose(decision.target.error_deg, 30.0)


def test_default_recapture_window_ignores_far_side_wall_candidate():
    controller = LaserTrackerController(
        layout="rear_front",
        response_dist=0.55,
        command_smooth=1.0,
    )

    controller.compute([0.6], [-178.0], dt=0.05)
    decision = controller.compute([0.62], [-142.0], dt=0.05)

    assert decision.state == "recapture"
    assert decision.target is None


def test_default_target_distance_rejects_far_wall_candidate():
    target = select_target(
        [1.15],
        [-180.0],
        layout="rear_front",
        search_angle=20.0,
        response_dist=0.55,
        min_distance=0.12,
        max_distance=1.0,
    )

    assert target is None


def test_front_zero_layout_preserves_original_turn_direction_sign():
    assert tracker_error_deg(15.0, "front_zero") == -15.0
    assert tracker_error_deg(-15.0, "front_zero") == 15.0
