#!/usr/bin/env python
# coding:utf-8
"""Analyze navigation metric JSON files and print tuning suggestions."""

from __future__ import print_function

import argparse
import sys
from pathlib import Path

try:
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        filter_by_route,
        fmt_optional,
        goal_elapsed_time,
        latest_metric_paths,
        load_metric,
        risk_level,
        score_metric,
        value,
    )
except ModuleNotFoundError:  # pragma: no cover - source-tree convenience
    sys.path.append(str(Path(__file__).resolve().parents[1]))
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        filter_by_route,
        fmt_optional,
        goal_elapsed_time,
        latest_metric_paths,
        load_metric,
        risk_level,
        score_metric,
        value,
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Analyze yahboomcar navigation metric JSON files."
    )
    parser.add_argument(
        "files",
        nargs="*",
        help="Metric JSON files. If omitted, the latest files in the metrics directory are used.",
    )
    parser.add_argument(
        "--dir",
        default=DEFAULT_METRICS_DIR,
        help="Metrics directory used when files are omitted.",
    )
    parser.add_argument(
        "--latest",
        type=int,
        default=3,
        help="Number of latest metric files to analyze when files are omitted.",
    )
    parser.add_argument(
        "--route",
        default=None,
        help="Only analyze metrics with this route_id.",
    )
    return parser.parse_args()


def metric_files(args):
    if args.files:
        return [Path(path) for path in args.files]

    return latest_metric_paths(args.dir, args.latest)


def suggestions(data):
    items = []
    profile = data.get("profile", "unknown")
    min_front = data.get("min_front_range")

    if value(data, "pose_jump_count"):
        items.append(
            "AMCL has pose jumps: verify initial pose, map quality, scan topic, and consider raising max_beams or particles."
        )

    if value(data, "amcl_max_xy_stddev") >= 0.3:
        items.append(
            "AMCL position uncertainty is high: improve initial pose, map quality, or particle settings before raising speed."
        )

    if value(data, "amcl_max_yaw_stddev") >= 0.5:
        items.append(
            "AMCL yaw uncertainty is high: check odom calibration, scan filtering, and map alignment."
        )

    if value(data, "goal_count") > 0 and not data.get("goal_reached", False):
        items.append(
            "Goal was not reached: inspect final_goal_distance, local obstacles, and near-goal DWA tolerances."
        )

    if (
        data.get("goal_reached", False)
        and data.get("goal_yaw_reached") is False
        and data.get("final_goal_yaw_error") is not None
    ):
        items.append(
            "Goal position reached but yaw error is high: tune RotateToGoal and angular limits."
        )

    if value(data, "stuck_events"):
        items.append(
            "Stuck events detected: relax xy_goal_tolerance slightly, reduce RotateToGoal scale, or lower speed near goal."
        )

    if value(data, "cmd_gap_count"):
        items.append(
            "Control command gaps detected: check controller frequency, Jetson CPU load, and Nav2 controller logs."
        )

    if value(data, "cmd_roughness_events"):
        items.append(
            "Abrupt velocity command changes detected: lower acceleration limits or angular velocity before increasing speed."
        )

    if value(data, "turn_reversals") >= 6:
        items.append(
            "Frequent turn reversals: lower PathAlign/GoalAlign gains or reduce vtheta_samples for DWA."
        )

    if min_front is not None and min_front < 0.32:
        items.append(
            "Low front clearance: increase inflation_radius/BaseObstacle.scale or lower max_vel_x in narrow areas."
        )

    if value(data, "near_obstacle_samples") >= 10:
        items.append(
            "Many near-obstacle samples: compare local costmap inflation in RViz and slow the fast profile first."
        )

    if (
        data.get("goal_reached", False)
        and data.get("goal_path_efficiency") is not None
        and value(data, "goal_direct_distance") >= 0.5
        and data.get("goal_path_efficiency") < 0.5
    ):
        items.append(
            "Goal path efficiency is low: compare the global path, local planner alignment, and obstacle inflation."
        )

    if "fast" in str(profile).lower() and risk_level(data) != "low":
        items.append(
            "Fast profile is not yet clean: keep n3 as default and reduce fast max_vel_x/max_speed_xy before raising speed."
        )

    if not items:
        items.append(
            "Metrics look usable; choose the profile with the best score, shorter duration, and acceptable clearance."
        )

    return items


def print_summary(metrics):
    header = (
        "profile",
        "score",
        "risk",
        "duration",
        "goal_t",
        "active",
        "min_front",
        "goal",
        "goal_d",
        "yaw_e",
        "amcl_xy",
        "amcl_yaw",
        "eff",
        "cmd_gap",
        "rough",
        "turns",
        "stuck",
        "jumps",
    )
    print("%-14s %5s %-6s %8s %8s %8s %9s %8s %7s %5s %7s %8s %5s %7s %6s %6s %6s %6s" % header)
    print("-" * 150)
    for data in metrics:
        row = (
            str(data.get("profile", "unknown"))[:14],
            "%.1f" % score_metric(data),
            risk_level(data),
            "%.1f" % value(data, "duration_seconds"),
            fmt_optional(goal_elapsed_time(data)),
            "%.1f" % value(data, "cmd_active_seconds"),
            fmt_optional(data.get("min_front_range")),
            goal_status(data),
            fmt_optional(data.get("final_goal_distance")),
            fmt_optional(data.get("final_goal_yaw_error")),
            fmt_optional(data.get("amcl_max_xy_stddev")),
            fmt_optional(data.get("amcl_max_yaw_stddev")),
            fmt_optional(data.get("goal_path_efficiency")),
            "%.1f" % value(data, "cmd_gap_count"),
            "%.1f" % value(data, "cmd_roughness_events"),
            str(value(data, "turn_reversals")),
            str(value(data, "stuck_events")),
            str(value(data, "pose_jump_count")),
        )
        print("%-14s %5s %-6s %8s %8s %8s %9s %8s %7s %5s %7s %8s %5s %7s %6s %6s %6s %6s" % row)


def print_recommendations(metrics):
    ranked = sorted(metrics, key=score_metric, reverse=True)
    if ranked:
        best = ranked[0]
        print("")
        print("Best current profile: %s (score %.1f, risk %s)" % (
            best.get("profile", "unknown"),
            score_metric(best),
            risk_level(best),
        ))

    print("")
    print("Tuning suggestions:")
    for data in metrics:
        print("")
        print("[%s] %s" % (data.get("profile", "unknown"), data.get("_path", "")))
        for item in suggestions(data):
            print("- %s" % item)


def goal_status(data):
    if value(data, "goal_count") <= 0:
        return "none"
    return "yes" if data.get("goal_reached", False) else "no"


def main():
    args = parse_args()
    paths = metric_files(args)
    if not paths:
        print("No metric files found. Run nav_test_monitor first.")
        return 1

    metrics = []
    for path in paths:
        metrics.append(load_metric(path))
    metrics = filter_by_route(metrics, args.route)
    if not metrics:
        print("No metric files matched route '%s'." % args.route)
        return 1

    print_summary(metrics)
    print_recommendations(metrics)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
