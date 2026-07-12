#!/usr/bin/env python
# coding:utf-8
"""Decide whether a DWA candidate profile is better than the baseline."""

from __future__ import print_function

import argparse
import sys
from pathlib import Path

try:
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        filter_by_route,
        comparable_time,
        fmt_optional,
        load_metrics,
        metric_paths as find_metric_paths,
        risk_label,
        risk_rank,
        score_metric,
        select_profile_metric,
        value,
    )
except ModuleNotFoundError:  # pragma: no cover - source-tree convenience
    sys.path.append(str(Path(__file__).resolve().parents[1]))
    from yahboomcar_nav.metrics_utils import (
        DEFAULT_METRICS_DIR,
        filter_by_route,
        comparable_time,
        fmt_optional,
        load_metrics,
        metric_paths as find_metric_paths,
        risk_label,
        risk_rank,
        score_metric,
        select_profile_metric,
        value,
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Compare DWA candidate metrics against a baseline run."
    )
    parser.add_argument(
        "files",
        nargs="*",
        help="Metric JSON files. If omitted, latest baseline and candidate files are loaded from --dir.",
    )
    parser.add_argument(
        "--dir",
        default=DEFAULT_METRICS_DIR,
        help="Metrics directory used when files are omitted.",
    )
    parser.add_argument(
        "--baseline",
        default="dwa_stable",
        help="Baseline profile name substring.",
    )
    parser.add_argument(
        "--candidate",
        default="dwa_candidate",
        help="Candidate profile name substring.",
    )
    parser.add_argument(
        "--route",
        default=None,
        help="Only compare metrics with this route_id.",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=1,
        help="Compare the average of the latest N runs per profile.",
    )
    parser.add_argument(
        "--min-score-gain",
        type=float,
        default=2.0,
        help="Minimum score improvement required for acceptance unless runtime clearly improves.",
    )
    parser.add_argument(
        "--min-front-range",
        type=float,
        default=0.32,
        help="Minimum acceptable candidate min_front_range.",
    )
    return parser.parse_args()


def metric_paths(args):
    if args.files:
        return [Path(path) for path in args.files]

    return find_metric_paths(args.dir)


def acceptance_checks(baseline, candidate, args):
    checks = []
    baseline_score = score_metric(baseline)
    candidate_score = score_metric(candidate)
    baseline_duration = comparable_time(baseline)
    candidate_duration = comparable_time(candidate)
    baseline_front = baseline.get("min_front_range")
    candidate_front = candidate.get("min_front_range")
    baseline_efficiency = baseline.get("goal_path_efficiency")
    candidate_efficiency = candidate.get("goal_path_efficiency")
    baseline_yaw_error = baseline.get("final_goal_yaw_error")
    candidate_yaw_error = candidate.get("final_goal_yaw_error")
    baseline_amcl_xy = baseline.get("amcl_max_xy_stddev")
    candidate_amcl_xy = candidate.get("amcl_max_xy_stddev")
    baseline_amcl_yaw = baseline.get("amcl_max_yaw_stddev")
    candidate_amcl_yaw = candidate.get("amcl_max_yaw_stddev")

    checks.append((
        value(candidate, "goal_count") <= 0 or candidate.get("goal_reached", False),
        "candidate must reach the observed goal",
    ))
    checks.append((
        risk_rank(candidate) <= risk_rank(baseline),
        "candidate risk must not be worse than baseline",
    ))
    checks.append((
        value(candidate, "stuck_events") <= value(baseline, "stuck_events"),
        "candidate stuck_events must not increase",
    ))
    checks.append((
        value(candidate, "pose_jump_count") <= value(baseline, "pose_jump_count"),
        "candidate pose_jump_count must not increase",
    ))
    checks.append((
        candidate.get("goal_yaw_reached", True)
        or value(candidate, "goal_count") <= 0
        or not candidate.get("goal_reached", False),
        "candidate must satisfy goal yaw when position is reached",
    ))
    checks.append((
        value(candidate, "cmd_gap_count") <= value(baseline, "cmd_gap_count"),
        "candidate cmd_gap_count must not increase",
    ))
    checks.append((
        value(candidate, "cmd_max_gap") <= max(0.5, value(baseline, "cmd_max_gap") + 0.1),
        "candidate cmd_max_gap must stay close to baseline",
    ))
    checks.append((
        value(candidate, "cmd_roughness_events") <= value(baseline, "cmd_roughness_events") + 2,
        "candidate cmd_roughness_events must not materially increase",
    ))
    checks.append((
        value(candidate, "cmd_max_angular_accel") <= max(2.0, value(baseline, "cmd_max_angular_accel") + 0.5),
        "candidate cmd_max_angular_accel must stay close to baseline",
    ))
    checks.append((
        candidate_front is None or candidate_front >= args.min_front_range,
        "candidate front clearance must stay above %.2fm" % args.min_front_range,
    ))

    if baseline_front is not None and candidate_front is not None:
        checks.append((
            candidate_front + 0.03 >= baseline_front,
            "candidate front clearance must be close to baseline",
        ))

    if baseline_efficiency is not None and candidate_efficiency is not None:
        checks.append((
            candidate_efficiency + 0.08 >= baseline_efficiency,
            "candidate goal_path_efficiency must stay close to baseline",
        ))
        checks.append((
            candidate_efficiency >= 0.35 or value(candidate, "goal_direct_distance") < 0.5,
            "candidate goal_path_efficiency must not be very low",
        ))

    if baseline_yaw_error is not None and candidate_yaw_error is not None:
        checks.append((
            candidate_yaw_error <= max(0.35, baseline_yaw_error + 0.15),
            "candidate final_goal_yaw_error must stay close to baseline",
        ))

    if baseline_amcl_xy is not None and candidate_amcl_xy is not None:
        checks.append((
            candidate_amcl_xy <= max(0.35, baseline_amcl_xy + 0.08),
            "candidate amcl_max_xy_stddev must stay close to baseline",
        ))

    if baseline_amcl_yaw is not None and candidate_amcl_yaw is not None:
        checks.append((
            candidate_amcl_yaw <= max(0.5, baseline_amcl_yaw + 0.12),
            "candidate amcl_max_yaw_stddev must stay close to baseline",
        ))

    runtime_better = (
        baseline_duration > 0.0
        and candidate_duration > 0.0
        and candidate_duration <= baseline_duration * 0.95
        and candidate_score >= baseline_score - 1.0
    )
    score_better = candidate_score >= baseline_score + args.min_score_gain
    checks.append((
        score_better or runtime_better,
        "candidate must improve score or reduce duration without losing safety score",
    ))
    return checks


def print_metric(label, data):
    print(
        "%-10s profile=%s score=%.1f risk=%s time=%.1f min_front=%s goal=%s yaw_e=%s amcl_xy=%s eff=%s cmd_gap=%.1f max_gap=%.2f rough=%.1f max_ang_acc=%.2f turns=%.1f stuck=%.1f jumps=%.1f"
        % (
            label,
            data.get("profile", "unknown"),
            score_metric(data),
            risk_label(risk_rank(data)),
            comparable_time(data),
            fmt_optional(data.get("min_front_range")),
            goal_status(data),
            fmt_optional(data.get("final_goal_yaw_error")),
            fmt_optional(data.get("amcl_max_xy_stddev")),
            fmt_optional(data.get("goal_path_efficiency")),
            float(value(data, "cmd_gap_count")),
            float(value(data, "cmd_max_gap")),
            float(value(data, "cmd_roughness_events")),
            float(value(data, "cmd_max_angular_accel")),
            float(value(data, "turn_reversals")),
            float(value(data, "stuck_events")),
            float(value(data, "pose_jump_count")),
        )
    )


def goal_status(data):
    if value(data, "goal_count") <= 0:
        return "none"
    return "yes" if data.get("goal_reached", False) else "no"


def main():
    args = parse_args()
    paths = metric_paths(args)
    if not paths:
        print("No metric files found. Run nav_test_monitor first.")
        return 1

    metrics = load_metrics(paths)
    metrics = filter_by_route(metrics, args.route)
    if not metrics:
        print("No metric files matched route '%s'." % args.route)
        return 1
    baseline, baseline_runs = select_profile_metric(metrics, args.baseline, args.trials)
    candidate, candidate_runs = select_profile_metric(metrics, args.candidate, args.trials)
    if baseline is None:
        print("No baseline metric found for '%s'." % args.baseline)
        return 1
    if candidate is None:
        print("No candidate metric found for '%s'." % args.candidate)
        return 1

    if args.trials > 1:
        print(
            "Using %d baseline run(s) and %d candidate run(s) for averaged acceptance."
            % (len(baseline_runs), len(candidate_runs))
        )
        if len(baseline_runs) < args.trials or len(candidate_runs) < args.trials:
            print(
                "WARN: requested %d trial(s), but fewer matching files were found."
                % args.trials
            )

    print_metric("baseline", baseline)
    print_metric("candidate", candidate)
    print("")
    print("Acceptance checks:")
    checks = acceptance_checks(baseline, candidate, args)
    accepted = True
    for passed, reason in checks:
        status = "PASS" if passed else "FAIL"
        print("- %s: %s" % (status, reason))
        accepted = accepted and passed

    print("")
    if accepted:
        print("ACCEPT: candidate is better enough to consider promoting after one more repeat run.")
        return 0

    print("REJECT: keep the current baseline and generate another candidate from the latest metric.")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
