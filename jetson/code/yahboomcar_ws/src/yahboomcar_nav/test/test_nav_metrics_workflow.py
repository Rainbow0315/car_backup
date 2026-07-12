import sys
import json
from types import SimpleNamespace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from yahboomcar_nav.accept_dwa_candidate import acceptance_checks, select_profile_metric
from yahboomcar_nav.summarize_nav_metrics import best_by_route, grouped_profile_metrics
from yahboomcar_nav.tune_dwa_profile import load_selected_metric, tune_profile
from yahboomcar_nav.metrics_utils import (
    average_metric,
    comparable_time,
    filter_by_route,
    goal_elapsed_time,
    latest_for_profile,
    risk_level,
    score_metric,
)


def metric(profile, route="lab_loop_a", started_at="2026-07-12T10:00:00", **overrides):
    data = {
        "profile": profile,
        "route_id": route,
        "started_at": started_at,
        "duration_seconds": 60.0,
        "cmd_active_seconds": 45.0,
        "cmd_gap_count": 0,
        "cmd_max_gap": 0.0,
        "cmd_roughness_events": 0,
        "cmd_max_linear_accel": 0.0,
        "cmd_max_angular_accel": 0.0,
        "turn_reversals": 2,
        "min_front_range": 0.36,
        "near_obstacle_samples": 1,
        "goal_count": 0,
        "goal_elapsed_seconds": None,
        "goal_yaw_reached": True,
        "final_goal_yaw_error": None,
        "goal_direct_distance": None,
        "goal_path_distance": 0.0,
        "goal_path_efficiency": None,
        "pose_jump_count": 0,
        "amcl_final_xy_stddev": None,
        "amcl_max_xy_stddev": None,
        "amcl_final_yaw_stddev": None,
        "amcl_max_yaw_stddev": None,
        "stuck_events": 0,
    }
    data.update(overrides)
    return data


def accept_args(**overrides):
    args = {
        "min_score_gain": 2.0,
        "min_front_range": 0.32,
    }
    args.update(overrides)
    return SimpleNamespace(**args)


def tune_args(tmp_path, **overrides):
    args = {
        "metric": None,
        "dir": str(tmp_path),
        "route": "lab_loop_a",
        "profile": "dwa_candidate",
        "trials": 1,
    }
    args.update(overrides)
    return SimpleNamespace(**args)


def write_metric(tmp_path, name, data):
    path = tmp_path / name
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def dwa_profile():
    return {
        "amcl": {
            "ros__parameters": {
                "max_beams": 80,
                "min_particles": 500,
                "max_particles": 2000,
            }
        },
        "controller_server": {
            "ros__parameters": {
                "goal_checker": {
                    "xy_goal_tolerance": 0.18,
                },
                "FollowPath": {
                    "debug_trajectory_details": True,
                    "xy_goal_tolerance": 0.18,
                    "RotateToGoal.scale": 12.0,
                    "RotateToGoal.slowing_factor": 3.0,
                    "PathAlign.scale": 40.0,
                    "GoalAlign.scale": 30.0,
                    "PathDist.scale": 40.0,
                    "GoalDist.scale": 30.0,
                    "BaseObstacle.scale": 0.5,
                    "max_vel_x": 0.20,
                    "max_speed_xy": 0.26,
                    "min_vel_theta": -0.6,
                    "max_vel_theta": 0.6,
                    "acc_lim_x": 0.5,
                    "decel_lim_x": -0.3,
                    "acc_lim_theta": 0.6,
                    "decel_lim_theta": -0.5,
                    "vx_samples": 30,
                    "vtheta_samples": 40,
                    "sim_time": 2.0,
                },
            }
        },
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": {
                    "inflation_layer": {
                        "inflation_radius": 0.30,
                    },
                }
            }
        },
        "global_costmap": {
            "global_costmap": {
                "ros__parameters": {
                    "inflation_layer": {
                        "inflation_radius": 0.30,
                    },
                }
            }
        },
    }


def test_filter_by_route_keeps_only_matching_route():
    metrics = [
        metric("dwa_stable", route="lab_loop_a"),
        metric("dwa_candidate", route="lab_loop_a"),
        metric("dwa_candidate", route="other_route", stuck_events=3),
    ]

    filtered = filter_by_route(metrics, "lab_loop_a")

    assert len(filtered) == 2
    assert {item["route_id"] for item in filtered} == {"lab_loop_a"}


def test_latest_for_profile_uses_run_time_order():
    metrics = [
        metric("dwa_candidate", started_at="2026-07-12T10:00:00", duration_seconds=60.0),
        metric("dwa_candidate", started_at="2026-07-12T10:05:00", duration_seconds=50.0),
    ]

    latest = latest_for_profile(metrics, "dwa_candidate")

    assert latest["duration_seconds"] == 50.0


def test_average_metric_uses_worst_clearance_for_safety():
    metrics = [
        metric("dwa_candidate", min_front_range=0.40, duration_seconds=50.0),
        metric("dwa_candidate", min_front_range=0.34, duration_seconds=52.0),
        metric("dwa_candidate", min_front_range=0.36, duration_seconds=54.0),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["duration_seconds"] == 52.0
    assert averaged["min_front_range"] == 0.34
    assert risk_level(averaged) == "low"


def test_average_metric_uses_worst_cmd_gap_for_control_stability():
    metrics = [
        metric("dwa_candidate", cmd_gap_count=0, cmd_max_gap=0.12),
        metric("dwa_candidate", cmd_gap_count=2, cmd_max_gap=0.62),
        metric("dwa_candidate", cmd_gap_count=1, cmd_max_gap=0.30),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["cmd_gap_count"] == 1.0
    assert averaged["cmd_max_gap"] == 0.62
    assert risk_level(averaged) == "medium"


def test_average_metric_uses_worst_cmd_accel_for_smoothness():
    metrics = [
        metric("dwa_candidate", cmd_roughness_events=1, cmd_max_linear_accel=0.4, cmd_max_angular_accel=1.0),
        metric("dwa_candidate", cmd_roughness_events=7, cmd_max_linear_accel=1.3, cmd_max_angular_accel=2.2),
        metric("dwa_candidate", cmd_roughness_events=4, cmd_max_linear_accel=0.8, cmd_max_angular_accel=1.7),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["cmd_roughness_events"] == 4.0
    assert averaged["cmd_max_linear_accel"] == 1.3
    assert averaged["cmd_max_angular_accel"] == 2.2


def test_average_metric_uses_worst_amcl_uncertainty():
    metrics = [
        metric("dwa_candidate", amcl_max_xy_stddev=0.18, amcl_max_yaw_stddev=0.30),
        metric("dwa_candidate", amcl_max_xy_stddev=0.42, amcl_max_yaw_stddev=0.62),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["amcl_max_xy_stddev"] == 0.42
    assert averaged["amcl_max_yaw_stddev"] == 0.62
    assert risk_level(averaged) == "low"


def test_average_metric_uses_worst_goal_distance():
    metrics = [
        metric("dwa_candidate", goal_count=1, goal_reached=True, final_goal_distance=0.12),
        metric("dwa_candidate", goal_count=1, goal_reached=False, final_goal_distance=0.80),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["goal_reached"] is False
    assert averaged["final_goal_distance"] == 0.80


def test_average_metric_uses_worst_goal_yaw_error():
    metrics = [
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_yaw_reached=True, final_goal_yaw_error=0.12),
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_yaw_reached=False, final_goal_yaw_error=0.90),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["goal_yaw_reached"] is False
    assert averaged["final_goal_yaw_error"] == 0.90
    assert risk_level(averaged) == "medium"


def test_average_metric_uses_worst_goal_path_efficiency():
    metrics = [
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_direct_distance=2.0, goal_path_distance=3.0, goal_path_efficiency=0.67),
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_direct_distance=2.0, goal_path_distance=5.0, goal_path_efficiency=0.40),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["goal_path_efficiency"] == 0.40
    assert score_metric(averaged) < score_metric(metrics[0])


def test_average_metric_averages_goal_elapsed_time():
    metrics = [
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_elapsed_seconds=20.0),
        metric("dwa_candidate", goal_count=1, goal_reached=True, goal_elapsed_seconds=30.0),
    ]

    averaged = average_metric(metrics, "dwa_candidate")

    assert averaged["goal_elapsed_seconds"] == 25.0


def test_acceptance_passes_safer_faster_candidate():
    baseline = metric("dwa_stable", duration_seconds=60.0, turn_reversals=4)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=54.0,
        turn_reversals=2,
        near_obstacle_samples=0,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert all(passed for passed, _ in checks)
    assert score_metric(candidate) > score_metric(baseline)


def test_acceptance_uses_goal_elapsed_time_before_total_duration():
    baseline = metric(
        "dwa_stable",
        duration_seconds=60.0,
        goal_count=1,
        goal_reached=True,
        goal_elapsed_seconds=40.0,
        turn_reversals=4,
    )
    candidate = metric(
        "dwa_candidate",
        duration_seconds=90.0,
        goal_count=1,
        goal_reached=True,
        goal_elapsed_seconds=34.0,
        turn_reversals=2,
        near_obstacle_samples=0,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert comparable_time(candidate) == 34.0
    assert all(passed for passed, _ in checks)


def test_acceptance_rejects_low_clearance_and_stuck_candidate():
    baseline = metric("dwa_stable", duration_seconds=60.0, min_front_range=0.38)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=50.0,
        min_front_range=0.21,
        turn_reversals=8,
        near_obstacle_samples=20,
        stuck_events=1,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "high"


def test_acceptance_rejects_candidate_with_more_cmd_gaps():
    baseline = metric("dwa_stable", cmd_gap_count=0, cmd_max_gap=0.10)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        turn_reversals=0,
        near_obstacle_samples=0,
        cmd_gap_count=3,
        cmd_max_gap=1.20,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "high"


def test_acceptance_rejects_candidate_with_more_cmd_roughness():
    baseline = metric("dwa_stable", cmd_roughness_events=1, cmd_max_angular_accel=1.0)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        turn_reversals=0,
        near_obstacle_samples=0,
        cmd_roughness_events=8,
        cmd_max_angular_accel=2.6,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "medium"


def test_acceptance_rejects_candidate_with_low_path_efficiency():
    baseline = metric(
        "dwa_stable",
        goal_count=1,
        goal_reached=True,
        goal_direct_distance=2.0,
        goal_path_distance=3.0,
        goal_path_efficiency=0.67,
    )
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        turn_reversals=0,
        near_obstacle_samples=0,
        goal_count=1,
        goal_reached=True,
        goal_direct_distance=2.0,
        goal_path_distance=6.0,
        goal_path_efficiency=0.33,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "medium"


def test_acceptance_rejects_candidate_with_goal_yaw_error():
    baseline = metric(
        "dwa_stable",
        goal_count=1,
        goal_reached=True,
        goal_yaw_reached=True,
        final_goal_yaw_error=0.12,
    )
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        turn_reversals=0,
        near_obstacle_samples=0,
        goal_count=1,
        goal_reached=True,
        goal_yaw_reached=False,
        final_goal_yaw_error=0.85,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "medium"


def test_acceptance_rejects_candidate_with_worse_amcl_uncertainty():
    baseline = metric("dwa_stable", amcl_max_xy_stddev=0.18, amcl_max_yaw_stddev=0.30)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        turn_reversals=0,
        near_obstacle_samples=0,
        amcl_max_xy_stddev=0.48,
        amcl_max_yaw_stddev=0.70,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert score_metric(candidate) < score_metric(baseline)


def test_acceptance_rejects_observed_goal_not_reached():
    baseline = metric("dwa_stable", goal_count=1, goal_reached=True)
    candidate = metric(
        "dwa_candidate",
        duration_seconds=45.0,
        goal_count=1,
        goal_reached=False,
        final_goal_distance=0.8,
    )

    checks = acceptance_checks(baseline, candidate, accept_args())

    assert not all(passed for passed, _ in checks)
    assert risk_level(candidate) == "high"


def test_goal_distance_penalty_scales_with_remaining_distance():
    near_miss = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=False,
        final_goal_distance=0.3,
    )
    far_miss = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=False,
        final_goal_distance=1.5,
    )

    assert score_metric(far_miss) < score_metric(near_miss)


def test_cmd_gap_penalty_reduces_score():
    clean = metric("dwa_candidate", cmd_gap_count=0, cmd_max_gap=0.10)
    gappy = metric("dwa_candidate", cmd_gap_count=4, cmd_max_gap=0.80)

    assert score_metric(gappy) < score_metric(clean)


def test_cmd_roughness_penalty_reduces_score():
    clean = metric("dwa_candidate", cmd_roughness_events=0, cmd_max_angular_accel=0.8)
    rough = metric("dwa_candidate", cmd_roughness_events=8, cmd_max_angular_accel=2.4)

    assert score_metric(rough) < score_metric(clean)


def test_low_goal_path_efficiency_reduces_score():
    efficient = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_direct_distance=2.0,
        goal_path_distance=3.0,
        goal_path_efficiency=0.67,
    )
    inefficient = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_direct_distance=2.0,
        goal_path_distance=6.0,
        goal_path_efficiency=0.33,
    )

    assert score_metric(inefficient) < score_metric(efficient)


def test_slow_goal_elapsed_time_reduces_score():
    fast = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_elapsed_seconds=20.0,
        goal_direct_distance=2.0,
    )
    slow = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_elapsed_seconds=80.0,
        goal_direct_distance=2.0,
    )

    assert score_metric(slow) < score_metric(fast)


def test_goal_yaw_error_reduces_score():
    aligned = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_yaw_reached=True,
        final_goal_yaw_error=0.10,
    )
    misaligned = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_yaw_reached=False,
        final_goal_yaw_error=0.90,
    )

    assert score_metric(misaligned) < score_metric(aligned)


def test_amcl_uncertainty_reduces_score_and_can_raise_risk():
    clean = metric("dwa_candidate", amcl_max_xy_stddev=0.12, amcl_max_yaw_stddev=0.20)
    uncertain = metric("dwa_candidate", amcl_max_xy_stddev=0.60, amcl_max_yaw_stddev=0.90)

    assert score_metric(uncertain) < score_metric(clean)
    assert risk_level(uncertain) == "high"


def test_goal_elapsed_time_falls_back_to_legacy_reached_at():
    data = metric(
        "dwa_candidate",
        goal_count=1,
        goal_reached=True,
        goal_elapsed_seconds=None,
        goal_reached_at_seconds=42.0,
    )

    assert goal_elapsed_time(data) == 42.0


def test_tune_profile_reduces_dwa_load_when_cmd_gaps_are_detected():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric("dwa_stable", cmd_gap_count=4, cmd_max_gap=0.72, min_front_range=0.40),
    )

    change_names = {name for name, _, _, _ in changes}

    assert "controller_server.ros__parameters.FollowPath.debug_trajectory_details" in change_names
    assert "controller_server.ros__parameters.FollowPath.vx_samples" in change_names
    assert "controller_server.ros__parameters.FollowPath.vtheta_samples" in change_names
    assert "controller_server.ros__parameters.FollowPath.sim_time" in change_names
    assert data["controller_server"]["ros__parameters"]["FollowPath"]["debug_trajectory_details"] is False
    assert data["controller_server"]["ros__parameters"]["FollowPath"]["vx_samples"] == 26
    assert data["controller_server"]["ros__parameters"]["FollowPath"]["vtheta_samples"] == 36
    assert data["controller_server"]["ros__parameters"]["FollowPath"]["sim_time"] == 1.8


def test_tune_profile_does_not_raise_speed_when_cmd_gaps_are_detected():
    data = dwa_profile()

    tune_profile(
        data,
        metric("dwa_stable", cmd_gap_count=3, cmd_max_gap=0.55, min_front_range=0.45),
    )

    follow = data["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["max_vel_x"] == 0.20
    assert follow["max_speed_xy"] == 0.26


def test_tune_profile_smooths_limits_when_cmd_roughness_is_detected():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric(
            "dwa_stable",
            cmd_roughness_events=8,
            cmd_max_linear_accel=1.4,
            cmd_max_angular_accel=2.3,
            min_front_range=0.42,
        ),
    )

    change_names = {name for name, _, _, _ in changes}
    follow = data["controller_server"]["ros__parameters"]["FollowPath"]

    assert "controller_server.ros__parameters.FollowPath.acc_lim_x" in change_names
    assert "controller_server.ros__parameters.FollowPath.decel_lim_x" in change_names
    assert "controller_server.ros__parameters.FollowPath.acc_lim_theta" in change_names
    assert "controller_server.ros__parameters.FollowPath.decel_lim_theta" in change_names
    assert "controller_server.ros__parameters.FollowPath.max_vel_theta" in change_names
    assert follow["acc_lim_x"] == 0.425
    assert follow["decel_lim_x"] == -0.255
    assert follow["acc_lim_theta"] == 0.51
    assert follow["decel_lim_theta"] == -0.425
    assert follow["min_vel_theta"] == -0.54
    assert follow["max_vel_theta"] == 0.54


def test_tune_profile_does_not_raise_speed_when_cmd_roughness_is_detected():
    data = dwa_profile()

    tune_profile(
        data,
        metric("dwa_stable", cmd_roughness_events=7, cmd_max_angular_accel=2.1, min_front_range=0.45),
    )

    follow = data["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["max_vel_x"] == 0.20
    assert follow["max_speed_xy"] == 0.26


def test_tune_profile_tightens_path_tracking_when_path_efficiency_is_low():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric(
            "dwa_stable",
            goal_count=1,
            goal_reached=True,
            goal_direct_distance=2.0,
            goal_path_distance=6.0,
            goal_path_efficiency=0.33,
            min_front_range=0.42,
        ),
    )

    change_names = {name for name, _, _, _ in changes}
    follow = data["controller_server"]["ros__parameters"]["FollowPath"]

    assert "controller_server.ros__parameters.FollowPath.PathDist.scale" in change_names
    assert "controller_server.ros__parameters.FollowPath.GoalDist.scale" in change_names
    assert "controller_server.ros__parameters.FollowPath.sim_time" in change_names
    assert follow["PathDist.scale"] == 44.0
    assert follow["GoalDist.scale"] == 33.0
    assert follow["sim_time"] == 1.9


def test_tune_profile_does_not_raise_speed_when_path_efficiency_is_low():
    data = dwa_profile()

    tune_profile(
        data,
        metric(
            "dwa_stable",
            goal_count=1,
            goal_reached=True,
            goal_direct_distance=2.0,
            goal_path_distance=6.0,
            goal_path_efficiency=0.33,
            min_front_range=0.45,
        ),
    )

    follow = data["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["max_vel_x"] == 0.20
    assert follow["max_speed_xy"] == 0.26


def test_tune_profile_raises_speed_once_when_goal_time_is_slow_but_clean():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric(
            "dwa_stable",
            goal_count=1,
            goal_reached=True,
            goal_elapsed_seconds=70.0,
            goal_direct_distance=2.0,
            goal_path_distance=2.6,
            goal_path_efficiency=0.77,
            min_front_range=0.45,
        ),
    )

    change_names = [name for name, _, _, _ in changes]
    follow = data["controller_server"]["ros__parameters"]["FollowPath"]

    assert change_names.count("controller_server.ros__parameters.FollowPath.max_vel_x") == 1
    assert follow["max_vel_x"] == 0.22
    assert follow["max_speed_xy"] == 0.28


def test_tune_profile_strengthens_rotate_to_goal_when_yaw_is_not_reached():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric(
            "dwa_stable",
            goal_count=1,
            goal_reached=True,
            goal_yaw_reached=False,
            final_goal_yaw_error=0.85,
            min_front_range=0.45,
        ),
    )

    change_names = {name for name, _, _, _ in changes}
    follow = data["controller_server"]["ros__parameters"]["FollowPath"]

    assert "controller_server.ros__parameters.FollowPath.RotateToGoal.scale" in change_names
    assert "controller_server.ros__parameters.FollowPath.GoalAlign.scale" in change_names
    assert "controller_server.ros__parameters.FollowPath.max_vel_theta" in change_names
    assert "controller_server.ros__parameters.FollowPath.acc_lim_theta" in change_names
    assert follow["RotateToGoal.scale"] == 13.2
    assert follow["GoalAlign.scale"] == 31.5
    assert follow["max_vel_theta"] == 0.65
    assert follow["acc_lim_theta"] == 0.65


def test_tune_profile_strengthens_amcl_when_uncertainty_is_high():
    data = dwa_profile()
    changes = tune_profile(
        data,
        metric(
            "dwa_stable",
            amcl_max_xy_stddev=0.38,
            amcl_max_yaw_stddev=0.55,
            min_front_range=0.45,
        ),
    )

    change_names = {name for name, _, _, _ in changes}
    amcl = data["amcl"]["ros__parameters"]
    follow = data["controller_server"]["ros__parameters"]["FollowPath"]

    assert "amcl.ros__parameters.max_beams" in change_names
    assert "amcl.ros__parameters.max_particles" in change_names
    assert "amcl.ros__parameters.min_particles" in change_names
    assert amcl["max_beams"] == 100
    assert amcl["max_particles"] == 2500
    assert amcl["min_particles"] == 600
    assert follow["max_vel_x"] == 0.20


def test_tune_profile_does_not_raise_speed_when_goal_yaw_is_not_reached():
    data = dwa_profile()

    tune_profile(
        data,
        metric(
            "dwa_stable",
            goal_count=1,
            goal_reached=True,
            goal_yaw_reached=False,
            final_goal_yaw_error=0.85,
            min_front_range=0.45,
        ),
    )

    follow = data["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["max_vel_x"] == 0.20
    assert follow["max_speed_xy"] == 0.26


def test_select_profile_metric_returns_average_and_runs_for_trials():
    metrics = [
        metric("dwa_candidate", started_at="2026-07-12T10:00:00", duration_seconds=60.0),
        metric("dwa_candidate", started_at="2026-07-12T10:05:00", duration_seconds=54.0),
        metric("dwa_candidate", started_at="2026-07-12T10:10:00", duration_seconds=51.0),
    ]

    averaged, runs = select_profile_metric(metrics, "dwa_candidate", 2)

    assert len(runs) == 2
    assert averaged["sample_count"] == 2
    assert averaged["duration_seconds"] == 52.5


def test_tune_load_selected_metric_filters_route_profile_and_averages(tmp_path):
    write_metric(
        tmp_path,
        "nav_metrics_1.json",
        metric("dwa_candidate", started_at="2026-07-12T10:00:00", duration_seconds=60.0),
    )
    write_metric(
        tmp_path,
        "nav_metrics_2.json",
        metric("dwa_candidate", started_at="2026-07-12T10:05:00", duration_seconds=54.0),
    )
    write_metric(
        tmp_path,
        "nav_metrics_3.json",
        metric("dwa_candidate", route="other_route", started_at="2026-07-12T10:10:00", duration_seconds=10.0),
    )

    selected, _, runs = load_selected_metric(tune_args(tmp_path, trials=2))

    assert len(runs) == 2
    assert selected["sample_count"] == 2
    assert selected["duration_seconds"] == 57.0
    assert all(item["route_id"] == "lab_loop_a" for item in runs)


def test_tune_load_selected_metric_rejects_manual_route_mismatch(tmp_path):
    path = write_metric(
        tmp_path,
        "nav_metrics_mismatch.json",
        metric("dwa_candidate", route="other_route"),
    )

    try:
        load_selected_metric(tune_args(tmp_path, metric=str(path), route="lab_loop_a"))
    except RuntimeError as exc:
        assert "does not match requested route" in str(exc)
    else:
        raise AssertionError("route mismatch should fail")


def test_summarize_groups_by_route_and_selects_best_profile():
    metrics = [
        metric("dwa_stable", route="route_a", duration_seconds=60.0, turn_reversals=4),
        metric("dwa_candidate", route="route_a", duration_seconds=54.0, turn_reversals=2, near_obstacle_samples=0),
        metric("dwa_stable", route="route_b", duration_seconds=50.0, turn_reversals=2, near_obstacle_samples=0),
        metric("dwa_candidate", route="route_b", duration_seconds=45.0, min_front_range=0.21, stuck_events=1),
    ]

    summaries = grouped_profile_metrics(metrics, trials=1)
    best = best_by_route(summaries)

    assert best["route_a"]["profile_base"] == "dwa_candidate"
    assert best["route_b"]["profile_base"] == "dwa_stable"
