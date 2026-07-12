#!/usr/bin/env python
# coding:utf-8
"""Shared helpers for navigation metric scoring and loading."""

from __future__ import print_function

import glob
import json
import os
from pathlib import Path


DEFAULT_METRICS_DIR = "~/.ros/yahboomcar_nav_metrics"


def metric_paths(metrics_dir, pattern="nav_metrics_*.json"):
    directory = Path(os.path.expanduser(metrics_dir))
    return [Path(path) for path in glob.glob(str(directory / pattern))]


def latest_metric_paths(metrics_dir, count):
    paths = metric_paths(metrics_dir)
    paths.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    return paths[: max(1, count)]


def load_metric(path):
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise RuntimeError("failed to read %s: %s" % (path, exc))
    if not isinstance(data, dict):
        raise RuntimeError("%s does not contain a JSON object" % path)
    data["_path"] = str(path)
    return data


def load_metrics(paths):
    return [load_metric(path) for path in paths]


def filter_by_route(metrics, route_id):
    if not route_id:
        return metrics
    return [
        metric for metric in metrics
        if str(metric.get("route_id", "default")) == str(route_id)
    ]


def value(data, key, default=0.0):
    item = data.get(key, default)
    if item is None:
        return default
    return item


def goal_elapsed_time(data):
    elapsed = data.get("goal_elapsed_seconds")
    if elapsed is not None:
        return elapsed
    if data.get("goal_reached", False):
        reached_at = data.get("goal_reached_at_seconds")
        if reached_at is not None:
            return reached_at
    return None


def comparable_time(data):
    elapsed = goal_elapsed_time(data)
    if elapsed is not None:
        return elapsed
    return value(data, "duration_seconds")


def score_metric(data):
    score = 100.0
    if value(data, "goal_count") > 0 and not data.get("goal_reached", False):
        score -= 25.0
        score -= min(20.0, value(data, "final_goal_distance") * 10.0)
    if (
        data.get("goal_reached", False)
        and data.get("goal_yaw_reached") is False
        and data.get("final_goal_yaw_error") is not None
    ):
        score -= min(14.0, value(data, "final_goal_yaw_error") * 12.0)
    if value(data, "amcl_max_xy_stddev") >= 0.45:
        score -= 12.0
    elif value(data, "amcl_max_xy_stddev") >= 0.3:
        score -= 6.0
    if value(data, "amcl_max_yaw_stddev") >= 0.7:
        score -= 8.0
    elif value(data, "amcl_max_yaw_stddev") >= 0.5:
        score -= 4.0
    score -= min(30.0, value(data, "stuck_events") * 12.0)
    score -= min(25.0, value(data, "pose_jump_count") * 8.0)
    score -= min(20.0, value(data, "turn_reversals") * 1.5)
    score -= min(15.0, value(data, "near_obstacle_samples") * 0.5)
    score -= min(15.0, value(data, "cmd_gap_count") * 2.0)
    score -= min(12.0, value(data, "cmd_roughness_events") * 1.5)

    max_gap = value(data, "cmd_max_gap")
    if max_gap >= 1.0:
        score -= 8.0
    elif max_gap >= 0.5:
        score -= 4.0

    if value(data, "cmd_max_linear_accel") >= 1.2:
        score -= 4.0
    if value(data, "cmd_max_angular_accel") >= 2.0:
        score -= 4.0

    min_front = data.get("min_front_range")
    if min_front is not None:
        if min_front < 0.22:
            score -= 18.0
        elif min_front < 0.32:
            score -= 10.0

    efficiency = data.get("goal_path_efficiency")
    if data.get("goal_reached", False) and efficiency is not None:
        direct_distance = value(data, "goal_direct_distance")
        if direct_distance >= 0.5:
            if efficiency < 0.35:
                score -= 10.0
            elif efficiency < 0.5:
                score -= 6.0

    elapsed = goal_elapsed_time(data)
    if data.get("goal_reached", False) and elapsed is not None:
        direct_distance = value(data, "goal_direct_distance")
        if direct_distance >= 0.5:
            seconds_per_meter = elapsed / direct_distance
            if seconds_per_meter > 45.0:
                score -= 8.0
            elif seconds_per_meter > 30.0:
                score -= 4.0

    duration = value(data, "duration_seconds")
    active = value(data, "cmd_active_seconds")
    if duration > 0.0 and active / duration < 0.15:
        score -= 8.0

    return max(0.0, round(score, 1))


def risk_rank(data):
    if value(data, "goal_count") > 0 and not data.get("goal_reached", False):
        return 3
    if (
        data.get("goal_reached", False)
        and data.get("goal_yaw_reached") is False
        and value(data, "final_goal_yaw_error") >= 0.8
    ):
        return 2
    if value(data, "amcl_max_xy_stddev") >= 0.55 or value(data, "amcl_max_yaw_stddev") >= 0.8:
        return 3
    if value(data, "pose_jump_count") or value(data, "stuck_events"):
        return 3
    if value(data, "cmd_gap_count") >= 3 and value(data, "cmd_max_gap") >= 1.0:
        return 3
    if value(data, "cmd_roughness_events") >= 10 and value(data, "cmd_max_angular_accel") >= 2.5:
        return 3
    min_front = data.get("min_front_range")
    if min_front is not None and min_front < 0.25:
        return 3
    efficiency = data.get("goal_path_efficiency")
    if (
        data.get("goal_reached", False)
        and efficiency is not None
        and value(data, "goal_direct_distance") >= 0.5
        and efficiency < 0.35
    ):
        return 2
    if value(data, "cmd_gap_count") >= 5 or value(data, "cmd_max_gap") >= 0.5:
        return 2
    if value(data, "cmd_roughness_events") >= 6:
        return 2
    if value(data, "turn_reversals") >= 6 or value(data, "near_obstacle_samples") >= 10:
        return 2
    return 1


def risk_label(rank):
    return {1: "low", 2: "medium", 3: "high"}.get(rank, "unknown")


def risk_level(data):
    return risk_label(risk_rank(data))


def fmt_optional(item):
    if item is None:
        return "none"
    try:
        return "%.2f" % float(item)
    except (TypeError, ValueError):
        return str(item)


def sort_by_run_time(metrics):
    return sorted(metrics, key=lambda item: item.get("started_at", "") or item.get("_path", ""))


def latest_for_profile(metrics, profile_part, count=1):
    profile_part = profile_part.lower()
    matches = [
        metric for metric in metrics
        if profile_part in str(metric.get("profile", "")).lower()
    ]
    matches = sort_by_run_time(matches)
    if count <= 1:
        return matches[-1] if matches else None
    return matches[-count:]


def average_metric(metrics, profile_name):
    if not metrics:
        return None

    averaged = {
        "profile": "%s_avg%d" % (profile_name, len(metrics)),
        "_path": ",".join(str(item.get("_path", "")) for item in metrics),
        "sample_count": len(metrics),
    }
    numeric_keys = [
        "duration_seconds",
        "cmd_active_seconds",
        "cmd_gap_count",
        "cmd_mean_interval",
        "cmd_roughness_events",
        "max_linear_speed",
        "max_angular_speed",
        "turn_reversals",
        "near_obstacle_samples",
        "goal_count",
        "goal_direct_distance",
        "goal_path_distance",
        "pose_jump_count",
        "amcl_final_xy_stddev",
        "amcl_final_yaw_stddev",
        "stuck_events",
        "scan_count",
        "pose_count",
        "odom_count",
    ]
    for key in numeric_keys:
        averaged[key] = sum(float(value(item, key)) for item in metrics) / len(metrics)

    cmd_gaps = [
        value(item, "cmd_max_gap") for item in metrics
        if item.get("cmd_max_gap") is not None
    ]
    averaged["cmd_max_gap"] = max(cmd_gaps) if cmd_gaps else 0.0
    linear_accels = [
        value(item, "cmd_max_linear_accel") for item in metrics
        if item.get("cmd_max_linear_accel") is not None
    ]
    angular_accels = [
        value(item, "cmd_max_angular_accel") for item in metrics
        if item.get("cmd_max_angular_accel") is not None
    ]
    averaged["cmd_max_linear_accel"] = max(linear_accels) if linear_accels else 0.0
    averaged["cmd_max_angular_accel"] = max(angular_accels) if angular_accels else 0.0
    amcl_xy_values = [
        item.get("amcl_max_xy_stddev") for item in metrics
        if item.get("amcl_max_xy_stddev") is not None
    ]
    amcl_yaw_values = [
        item.get("amcl_max_yaw_stddev") for item in metrics
        if item.get("amcl_max_yaw_stddev") is not None
    ]
    averaged["amcl_max_xy_stddev"] = max(amcl_xy_values) if amcl_xy_values else None
    averaged["amcl_max_yaw_stddev"] = max(amcl_yaw_values) if amcl_yaw_values else None

    if any(value(item, "goal_count") > 0 for item in metrics):
        averaged["goal_reached"] = all(
            item.get("goal_reached", False)
            for item in metrics
            if value(item, "goal_count") > 0
        )
    goal_distances = [
        item.get("final_goal_distance") for item in metrics
        if item.get("final_goal_distance") is not None
    ]
    averaged["final_goal_distance"] = max(goal_distances) if goal_distances else None
    yaw_errors = [
        item.get("final_goal_yaw_error") for item in metrics
        if item.get("final_goal_yaw_error") is not None
    ]
    averaged["final_goal_yaw_error"] = max(yaw_errors) if yaw_errors else None
    if any("goal_yaw_reached" in item for item in metrics):
        averaged["goal_yaw_reached"] = all(
            item.get("goal_yaw_reached", True)
            for item in metrics
        )
    elapsed_values = [
        goal_elapsed_time(item) for item in metrics
        if goal_elapsed_time(item) is not None
    ]
    averaged["goal_elapsed_seconds"] = (
        sum(float(item) for item in elapsed_values) / len(elapsed_values)
        if elapsed_values
        else None
    )
    efficiencies = [
        item.get("goal_path_efficiency") for item in metrics
        if item.get("goal_path_efficiency") is not None
    ]
    averaged["goal_path_efficiency"] = min(efficiencies) if efficiencies else None

    front_values = [
        item.get("min_front_range") for item in metrics
        if item.get("min_front_range") is not None
    ]
    scan_values = [
        item.get("min_scan_range") for item in metrics
        if item.get("min_scan_range") is not None
    ]
    averaged["min_front_range"] = min(front_values) if front_values else None
    averaged["min_scan_range"] = min(scan_values) if scan_values else None
    return averaged


def select_profile_metric(metrics, profile_part, trials):
    selected = latest_for_profile(metrics, profile_part, max(1, trials))
    if not selected:
        return None, []
    if isinstance(selected, list):
        return average_metric(selected, profile_part), selected
    return selected, [selected]
