#!/usr/bin/env python
# coding:utf-8
"""Summarize navigation metrics by route and profile."""

from __future__ import print_function

import argparse
import sys
from collections import defaultdict
from pathlib import Path

try:
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        average_metric,
        filter_by_route,
        fmt_optional,
        goal_elapsed_time,
        load_metrics,
        metric_paths,
        risk_level,
        score_metric,
        sort_by_run_time,
        value,
    )
except ModuleNotFoundError:  # pragma: no cover - source-tree convenience
    sys.path.append(str(Path(__file__).resolve().parents[1]))
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        average_metric,
        filter_by_route,
        fmt_optional,
        goal_elapsed_time,
        load_metrics,
        metric_paths,
        risk_level,
        score_metric,
        sort_by_run_time,
        value,
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Summarize yahboomcar navigation metrics by route and profile."
    )
    parser.add_argument(
        "files",
        nargs="*",
        help="Metric JSON files. If omitted, metrics are loaded from --dir.",
    )
    parser.add_argument(
        "--dir",
        default=DEFAULT_METRICS_DIR,
        help="Metrics directory used when files are omitted.",
    )
    parser.add_argument(
        "--route",
        default=None,
        help="Only summarize metrics with this route_id.",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=3,
        help="Average the latest N runs per route/profile.",
    )
    return parser.parse_args()


def input_paths(args):
    if args.files:
        return [Path(path) for path in args.files]
    return metric_paths(args.dir)


def grouped_profile_metrics(metrics, trials):
    groups = defaultdict(list)
    for metric in metrics:
        route = str(metric.get("route_id", "default"))
        profile = str(metric.get("profile", "unknown"))
        groups[(route, profile)].append(metric)

    summarized = []
    for (route, profile), items in sorted(groups.items()):
        selected = sort_by_run_time(items)[-max(1, trials):]
        averaged = average_metric(selected, profile) if len(selected) > 1 else selected[0]
        averaged["route_id"] = route
        averaged["profile_base"] = profile
        averaged["sample_count"] = len(selected)
        summarized.append(averaged)
    return summarized


def best_by_route(summaries):
    routes = defaultdict(list)
    for summary in summaries:
        routes[summary.get("route_id", "default")].append(summary)

    best = {}
    for route, items in routes.items():
        best[route] = sorted(
            items,
            key=lambda item: (
                score_metric(item),
                -value(item, "duration_seconds"),
                value(item, "min_front_range", 0.0),
            ),
            reverse=True,
        )[0]
    return best


def print_table(summaries):
    print("%-14s %-16s %5s %-6s %5s %8s %8s %9s %6s %7s %5s %7s %5s %7s %6s %6s %6s %6s" % (
        "route",
        "profile",
        "runs",
        "risk",
        "score",
        "duration",
        "goal_t",
        "min_front",
        "goal",
        "goal_d",
        "yaw_e",
        "amcl_xy",
        "eff",
        "cmd_gap",
        "rough",
        "turns",
        "stuck",
        "jumps",
    ))
    print("-" * 156)
    for item in summaries:
        print("%-14s %-16s %5d %-6s %5.1f %8.1f %8s %9s %6s %7s %5s %7s %5s %7.1f %6.1f %6.1f %6.1f %6.1f" % (
            str(item.get("route_id", "default"))[:14],
            str(item.get("profile_base", item.get("profile", "unknown")))[:16],
            int(item.get("sample_count", 1)),
            risk_level(item),
            score_metric(item),
            value(item, "duration_seconds"),
            fmt_optional(goal_elapsed_time(item)),
            fmt_optional(item.get("min_front_range")),
            goal_status(item),
            fmt_optional(item.get("final_goal_distance")),
            fmt_optional(item.get("final_goal_yaw_error")),
            fmt_optional(item.get("amcl_max_xy_stddev")),
            fmt_optional(item.get("goal_path_efficiency")),
            float(value(item, "cmd_gap_count")),
            float(value(item, "cmd_roughness_events")),
            float(value(item, "turn_reversals")),
            float(value(item, "stuck_events")),
            float(value(item, "pose_jump_count")),
        ))


def print_best(best):
    print("")
    print("Best profile per route:")
    for route, item in sorted(best.items()):
        print("- %s: %s score=%.1f risk=%s duration=%.1fs min_front=%s" % (
            route,
            item.get("profile_base", item.get("profile", "unknown")),
            score_metric(item),
            risk_level(item),
            value(item, "duration_seconds"),
            fmt_optional(item.get("min_front_range")),
        ))


def goal_status(data):
    if value(data, "goal_count") <= 0:
        return "none"
    return "yes" if data.get("goal_reached", False) else "no"


def main():
    args = parse_args()
    paths = input_paths(args)
    if not paths:
        print("No metric files found. Run nav_test_monitor first.")
        return 1

    metrics = load_metrics(paths)
    metrics = filter_by_route(metrics, args.route)
    if not metrics:
        print("No metric files matched route '%s'." % args.route)
        return 1

    summaries = grouped_profile_metrics(metrics, args.trials)
    print_table(summaries)
    print_best(best_by_route(summaries))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
