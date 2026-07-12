#!/usr/bin/env python
# coding:utf-8
"""Generate a DWA candidate profile from navigation metric JSON."""

from __future__ import print_function

import argparse
import glob
import json
import os
import sys
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover - depends on ROS image
    yaml = None

try:
    from yahboomcar_nav.metrics_utils import (
        average_metric,
        filter_by_route,
        goal_elapsed_time,
        load_metrics,
        select_profile_metric,
        sort_by_run_time,
    )
except ModuleNotFoundError:  # pragma: no cover - source-tree convenience
    sys.path.append(str(Path(__file__).resolve().parents[1]))
    from yahboomcar_nav.metrics_utils import (
        average_metric,
        filter_by_route,
        goal_elapsed_time,
        load_metrics,
        select_profile_metric,
        sort_by_run_time,
    )


DEFAULT_METRICS_DIR = "~/.ros/yahboomcar_nav_metrics"


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate params/dwa_nav_params_candidate.yaml from field-test metrics."
    )
    parser.add_argument(
        "metric",
        nargs="?",
        help="Metric JSON file. If omitted, the latest metric file is used.",
    )
    parser.add_argument(
        "--dir",
        default=DEFAULT_METRICS_DIR,
        help="Metrics directory used when metric is omitted.",
    )
    parser.add_argument(
        "--base",
        choices=["auto", "stable", "fast"],
        default="auto",
        help="Base DWA profile for the candidate.",
    )
    parser.add_argument(
        "--route",
        default=None,
        help="When metric is omitted, use the latest metric with this route_id.",
    )
    parser.add_argument(
        "--profile",
        default=None,
        help="When metric is omitted, use metrics whose profile contains this value.",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=1,
        help="When metric is omitted, average the latest N matching metrics.",
    )
    parser.add_argument(
        "--output",
        default=None,
        help="Output YAML path. Defaults to params/dwa_nav_params_candidate.yaml.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print proposed changes without writing the candidate profile.",
    )
    return parser.parse_args()


def find_package_root():
    source_root = Path(__file__).resolve().parents[1]
    if (source_root / "params").exists() and (source_root / "launch").exists():
        return source_root

    try:
        from ament_index_python.packages import get_package_share_directory

        share_root = Path(get_package_share_directory("yahboomcar_nav"))
        if (share_root / "params").exists() and (share_root / "launch").exists():
            return share_root
    except Exception:
        pass

    for parent in [Path.cwd()] + list(Path.cwd().parents):
        candidate = parent / "jetson" / "code" / "yahboomcar_ws" / "src" / "yahboomcar_nav"
        if (candidate / "params").exists() and (candidate / "launch").exists():
            return candidate

    return source_root


def latest_metric(metrics_dir, route_id=None):
    directory = Path(os.path.expanduser(metrics_dir))
    paths = [Path(path) for path in glob.glob(str(directory / "nav_metrics_*.json"))]
    paths.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    if not route_id:
        return paths[0] if paths else None
    for path in paths:
        try:
            metric = load_metric(path)
        except Exception:
            continue
        if str(metric.get("route_id", "default")) == str(route_id):
            return path
    return None


def metric_paths(metrics_dir):
    directory = Path(os.path.expanduser(metrics_dir))
    return [Path(path) for path in glob.glob(str(directory / "nav_metrics_*.json"))]


def load_metric(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise RuntimeError("%s does not contain a JSON object" % path)
    return data


def load_selected_metric(args):
    if args.metric:
        metric_path = Path(args.metric)
        metric = load_metric(metric_path)
        if args.route and str(metric.get("route_id", "default")) != str(args.route):
            raise RuntimeError(
                "Metric route '%s' does not match requested route '%s'."
                % (metric.get("route_id", "default"), args.route)
            )
        return metric, metric_path, [metric]

    if not args.profile and args.trials <= 1:
        metric_path = latest_metric(args.dir, args.route)
        if metric_path is None:
            return None, None, []
        metric = load_metric(metric_path)
        return metric, metric_path, [metric]

    metrics = load_metrics(metric_paths(args.dir))
    metrics = filter_by_route(metrics, args.route)
    if not metrics:
        return None, None, []
    if args.profile:
        metric, runs = select_profile_metric(metrics, args.profile, args.trials)
    else:
        runs = sort_by_run_time(metrics)[-max(1, args.trials):]
        metric = average_metric(runs, "selected_metrics") if args.trials > 1 else runs[-1]
    if metric is None:
        return None, None, []
    metric_path = Path(str(metric.get("_path", "averaged_metrics")))
    return metric, metric_path, runs


def load_yaml(path):
    if yaml is None:
        raise RuntimeError("PyYAML is not available; cannot read or write YAML profiles")
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise RuntimeError("%s must be a YAML mapping" % path)
    return data


def value(data, key, default=0.0):
    item = data.get(key, default)
    if item is None:
        return default
    return item


def choose_base(metric, package_root, base):
    if base == "stable":
        return package_root / "params" / "dwa_nav_params.yaml"
    if base == "fast":
        return package_root / "params" / "dwa_nav_params_fast.yaml"

    profile = str(metric.get("profile", "")).lower()
    if "fast" in profile:
        return package_root / "params" / "dwa_nav_params_fast.yaml"
    return package_root / "params" / "dwa_nav_params.yaml"


def nested(data, keys):
    current = data
    for key in keys:
        current = current[key]
    return current


def clamp(value_, low, high):
    return max(low, min(high, value_))


def rounded(value_):
    return round(float(value_), 3)


def set_param(changes, data, keys, new_value, reason):
    current = nested(data, keys)
    if isinstance(current, bool):
        adjusted = bool(new_value)
    elif isinstance(current, int):
        adjusted = int(round(new_value))
    else:
        adjusted = rounded(new_value)
    if adjusted == current:
        return
    parent = nested(data, keys[:-1])
    parent[keys[-1]] = adjusted
    changes.append(("%s" % ".".join(keys), current, adjusted, reason))


def tune_profile(data, metric):
    changes = []
    controller = ["controller_server", "ros__parameters"]
    follow = controller + ["FollowPath"]
    goal_checker = controller + ["goal_checker"]
    local_inflation = ["local_costmap", "local_costmap", "ros__parameters", "inflation_layer"]
    global_inflation = ["global_costmap", "global_costmap", "ros__parameters", "inflation_layer"]

    min_front = metric.get("min_front_range")
    stuck_events = value(metric, "stuck_events")
    turn_reversals = value(metric, "turn_reversals")
    pose_jumps = value(metric, "pose_jump_count")
    near_obstacle_samples = value(metric, "near_obstacle_samples")
    amcl_uncertain = (
        value(metric, "amcl_max_xy_stddev") >= 0.3
        or value(metric, "amcl_max_yaw_stddev") >= 0.5
    )
    cmd_gap_count = value(metric, "cmd_gap_count")
    cmd_max_gap = value(metric, "cmd_max_gap")
    control_gaps = cmd_gap_count >= 3 or cmd_max_gap >= 0.5
    cmd_roughness_events = value(metric, "cmd_roughness_events")
    cmd_max_linear_accel = value(metric, "cmd_max_linear_accel")
    cmd_max_angular_accel = value(metric, "cmd_max_angular_accel")
    rough_commands = (
        cmd_roughness_events >= 6
        or cmd_max_linear_accel >= 1.2
        or cmd_max_angular_accel >= 2.0
    )
    goal_path_efficiency = metric.get("goal_path_efficiency")
    inefficient_path = (
        metric.get("goal_reached", False)
        and goal_path_efficiency is not None
        and value(metric, "goal_direct_distance") >= 0.5
        and goal_path_efficiency < 0.5
    )
    elapsed = goal_elapsed_time(metric)
    slow_goal = (
        metric.get("goal_reached", False)
        and elapsed is not None
        and value(metric, "goal_direct_distance") >= 0.5
        and elapsed / value(metric, "goal_direct_distance") > 30.0
    )
    yaw_not_reached = (
        metric.get("goal_reached", False)
        and metric.get("goal_yaw_reached") is False
        and value(metric, "final_goal_yaw_error") >= 0.45
    )
    goal_missed = value(metric, "goal_count") > 0 and not metric.get("goal_reached", False)
    clean_run = (
        not goal_missed
        and stuck_events == 0
        and turn_reversals < 4
        and pose_jumps == 0
        and not amcl_uncertain
        and not control_gaps
        and not rough_commands
        and not inefficient_path
        and not slow_goal
        and not yaw_not_reached
        and near_obstacle_samples < 5
        and (min_front is None or min_front >= 0.38)
    )

    if pose_jumps or amcl_uncertain:
        amcl = ["amcl", "ros__parameters"]
        set_param(
            changes,
            data,
            amcl + ["max_beams"],
            clamp(nested(data, amcl + ["max_beams"]) + 20, 80, 140),
            "AMCL instability or uncertainty: use more laser beams for localization.",
        )
        set_param(
            changes,
            data,
            amcl + ["max_particles"],
            clamp(nested(data, amcl + ["max_particles"]) + 500, 2000, 3500),
            "AMCL instability or uncertainty: allow more particles before changing planner speed.",
        )
        set_param(
            changes,
            data,
            amcl + ["min_particles"],
            clamp(nested(data, amcl + ["min_particles"]) + 100, 500, 1000),
            "AMCL instability or uncertainty: keep a stronger minimum particle set.",
        )

    if stuck_events or goal_missed:
        set_param(
            changes,
            data,
            goal_checker + ["xy_goal_tolerance"],
            clamp(nested(data, goal_checker + ["xy_goal_tolerance"]) + 0.02, 0.18, 0.25),
            "Stuck or missed goal: slightly relax final-position tolerance.",
        )
        set_param(
            changes,
            data,
            follow + ["xy_goal_tolerance"],
            clamp(nested(data, follow + ["xy_goal_tolerance"]) + 0.02, 0.18, 0.25),
            "Stuck or missed goal: keep DWB goal tolerance aligned with goal checker.",
        )
        set_param(
            changes,
            data,
            follow + ["RotateToGoal.scale"],
            clamp(nested(data, follow + ["RotateToGoal.scale"]) * 0.85, 8.0, 14.0),
            "Stuck or missed goal: reduce aggressive rotate-to-goal behavior.",
        )
        set_param(
            changes,
            data,
            follow + ["RotateToGoal.slowing_factor"],
            clamp(nested(data, follow + ["RotateToGoal.slowing_factor"]) - 0.3, 2.0, 3.0),
            "Stuck or missed goal: reduce near-goal slowing.",
        )

    if turn_reversals >= 6:
        set_param(
            changes,
            data,
            follow + ["PathAlign.scale"],
            clamp(nested(data, follow + ["PathAlign.scale"]) * 0.85, 24.0, 40.0),
            "Turn reversals: reduce path alignment overcorrection.",
        )
        set_param(
            changes,
            data,
            follow + ["GoalAlign.scale"],
            clamp(nested(data, follow + ["GoalAlign.scale"]) * 0.85, 18.0, 30.0),
            "Turn reversals: reduce goal alignment overcorrection.",
        )
        set_param(
            changes,
            data,
            follow + ["vtheta_samples"],
            clamp(nested(data, follow + ["vtheta_samples"]) - 4, 28, 48),
            "Turn reversals: reduce angular search chatter.",
        )

    if control_gaps:
        set_param(
            changes,
            data,
            follow + ["debug_trajectory_details"],
            False,
            "Command gaps: disable detailed DWB trajectory debug output to reduce controller load.",
        )
        set_param(
            changes,
            data,
            follow + ["vx_samples"],
            clamp(nested(data, follow + ["vx_samples"]) - 4, 18, 30),
            "Command gaps: reduce linear velocity samples to keep command output continuous.",
        )
        set_param(
            changes,
            data,
            follow + ["vtheta_samples"],
            clamp(nested(data, follow + ["vtheta_samples"]) - 4, 28, 48),
            "Command gaps: reduce angular velocity samples to lower DWA compute cost.",
        )
        set_param(
            changes,
            data,
            follow + ["sim_time"],
            clamp(nested(data, follow + ["sim_time"]) * 0.9, 1.5, 2.2),
            "Command gaps: shorten trajectory simulation horizon for steadier controller timing.",
        )

    if rough_commands:
        set_param(
            changes,
            data,
            follow + ["acc_lim_x"],
            clamp(nested(data, follow + ["acc_lim_x"]) * 0.85, 0.25, 0.55),
            "Abrupt commands: lower linear acceleration limit for smoother speed changes.",
        )
        set_param(
            changes,
            data,
            follow + ["decel_lim_x"],
            clamp(nested(data, follow + ["decel_lim_x"]) * 0.85, -0.5, -0.2),
            "Abrupt commands: lower linear deceleration magnitude to avoid sharp braking.",
        )
        set_param(
            changes,
            data,
            follow + ["acc_lim_theta"],
            clamp(nested(data, follow + ["acc_lim_theta"]) * 0.85, 0.35, 0.75),
            "Abrupt commands: lower angular acceleration limit for smoother turning.",
        )
        set_param(
            changes,
            data,
            follow + ["decel_lim_theta"],
            clamp(nested(data, follow + ["decel_lim_theta"]) * 0.85, -0.8, -0.3),
            "Abrupt commands: lower angular deceleration magnitude to reduce yaw snaps.",
        )
        set_param(
            changes,
            data,
            follow + ["min_vel_theta"],
            clamp(nested(data, follow + ["min_vel_theta"]) * 0.9, -0.7, -0.35),
            "Abrupt commands: reduce reverse angular velocity limit.",
        )
        set_param(
            changes,
            data,
            follow + ["max_vel_theta"],
            clamp(nested(data, follow + ["max_vel_theta"]) * 0.9, 0.35, 0.7),
            "Abrupt commands: reduce angular velocity limit.",
        )

    if inefficient_path:
        set_param(
            changes,
            data,
            follow + ["PathDist.scale"],
            clamp(nested(data, follow + ["PathDist.scale"]) * 1.1, 30.0, 55.0),
            "Low path efficiency: favor trajectories closer to the global path.",
        )
        set_param(
            changes,
            data,
            follow + ["GoalDist.scale"],
            clamp(nested(data, follow + ["GoalDist.scale"]) * 1.1, 22.0, 42.0),
            "Low path efficiency: favor progress toward the goal.",
        )
        set_param(
            changes,
            data,
            follow + ["sim_time"],
            clamp(nested(data, follow + ["sim_time"]) * 0.95, 1.5, 2.2),
            "Low path efficiency: slightly shorten local rollout to reduce wandering.",
        )

    if yaw_not_reached and not rough_commands and turn_reversals < 6:
        set_param(
            changes,
            data,
            follow + ["RotateToGoal.scale"],
            clamp(nested(data, follow + ["RotateToGoal.scale"]) * 1.1, 8.0, 16.0),
            "Goal yaw error: strengthen rotate-to-goal behavior.",
        )
        set_param(
            changes,
            data,
            follow + ["GoalAlign.scale"],
            clamp(nested(data, follow + ["GoalAlign.scale"]) * 1.05, 18.0, 34.0),
            "Goal yaw error: modestly increase final heading alignment.",
        )
        set_param(
            changes,
            data,
            follow + ["max_vel_theta"],
            clamp(nested(data, follow + ["max_vel_theta"]) + 0.05, 0.45, 0.75),
            "Goal yaw error: allow slightly stronger final rotation.",
        )
        set_param(
            changes,
            data,
            follow + ["acc_lim_theta"],
            clamp(nested(data, follow + ["acc_lim_theta"]) + 0.05, 0.45, 0.8),
            "Goal yaw error: allow final heading correction to start more decisively.",
        )

    if slow_goal and not inefficient_path and not control_gaps and not rough_commands:
        set_param(
            changes,
            data,
            follow + ["max_vel_x"],
            clamp(nested(data, follow + ["max_vel_x"]) + 0.02, 0.16, 0.3),
            "Slow goal time: cautiously raise linear speed after stable goal completion.",
        )
        set_param(
            changes,
            data,
            follow + ["max_speed_xy"],
            clamp(nested(data, follow + ["max_speed_xy"]) + 0.02, 0.22, 0.34),
            "Slow goal time: keep speed limit aligned with max_vel_x.",
        )

    if (min_front is not None and min_front < 0.32) or near_obstacle_samples >= 10:
        set_param(
            changes,
            data,
            local_inflation + ["inflation_radius"],
            clamp(nested(data, local_inflation + ["inflation_radius"]) + 0.05, 0.3, 0.45),
            "Low clearance: expand local inflation around obstacles.",
        )
        set_param(
            changes,
            data,
            global_inflation + ["inflation_radius"],
            clamp(nested(data, global_inflation + ["inflation_radius"]) + 0.05, 0.3, 0.45),
            "Low clearance: keep global inflation consistent.",
        )
        set_param(
            changes,
            data,
            follow + ["BaseObstacle.scale"],
            clamp(nested(data, follow + ["BaseObstacle.scale"]) + 0.2, 0.5, 1.2),
            "Low clearance: penalize trajectories near obstacles.",
        )
        set_param(
            changes,
            data,
            follow + ["max_vel_x"],
            clamp(nested(data, follow + ["max_vel_x"]) * 0.9, 0.12, 0.3),
            "Low clearance: slow linear speed for the next candidate.",
        )
        set_param(
            changes,
            data,
            follow + ["max_speed_xy"],
            clamp(nested(data, follow + ["max_speed_xy"]) * 0.92, 0.18, 0.34),
            "Low clearance: keep speed limit aligned with max_vel_x.",
        )

    if clean_run:
        set_param(
            changes,
            data,
            follow + ["max_vel_x"],
            clamp(nested(data, follow + ["max_vel_x"]) + 0.02, 0.16, 0.32),
            "Clean run: cautiously raise linear speed.",
        )
        set_param(
            changes,
            data,
            follow + ["max_speed_xy"],
            clamp(nested(data, follow + ["max_speed_xy"]) + 0.02, 0.22, 0.36),
            "Clean run: keep speed limit aligned with max_vel_x.",
        )

    return changes


def write_candidate(path, data, metric_path, base_path, changes):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "# Auto-generated by tune_dwa_profile.py.",
        "# Metric source: %s" % metric_path,
        "# Base profile: %s" % base_path,
        "# Review and test with navigation_dwa_candidate_launch.py before replacing stable profiles.",
        "",
    ]
    lines.append(yaml.safe_dump(data, sort_keys=False, default_flow_style=False))
    path.write_text("\n".join(lines), encoding="utf-8")


def main():
    args = parse_args()
    package_root = find_package_root()
    try:
        metric, metric_path, metric_runs = load_selected_metric(args)
    except RuntimeError as exc:
        print(str(exc))
        return 1
    if metric is None:
        if args.route:
            print("No metric files found for route '%s'. Run nav_test_monitor first." % args.route)
        else:
            print("No metric files found. Run nav_test_monitor first.")
        return 1
    base_path = choose_base(metric, package_root, args.base)
    output_path = Path(args.output) if args.output else package_root / "params" / "dwa_nav_params_candidate.yaml"
    data = load_yaml(base_path)
    changes = tune_profile(data, metric)

    print("Metric: %s" % metric_path)
    if len(metric_runs) > 1:
        print("Averaged metrics: %d run(s)" % len(metric_runs))
    print("Base: %s" % base_path)
    print("Output: %s" % output_path)
    if changes:
        print("Proposed changes:")
        for name, old, new, reason in changes:
            print("- %s: %s -> %s (%s)" % (name, old, new, reason))
    else:
        print("No parameter changes proposed; current profile is already inside tuning bounds.")

    if args.dry_run:
        return 0

    write_candidate(output_path, data, metric_path, base_path, changes)
    print("Candidate profile written. Test it with n6 or navigation_dwa_candidate_launch.py.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
