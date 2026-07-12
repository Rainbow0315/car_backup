#!/usr/bin/env python
# coding:utf-8
"""Promote the DWA candidate profile after metric acceptance."""

from __future__ import print_function

import argparse
import shutil
import sys
from datetime import datetime
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover - depends on ROS image
    yaml = None

try:
    from yahboomcar_nav.accept_dwa_candidate import (
        acceptance_checks,
        metric_paths,
        print_metric,
        select_profile_metric,
    )
    from yahboomcar_nav.metrics_utils import DEFAULT_METRICS_DIR, filter_by_route, load_metrics
except ModuleNotFoundError:  # pragma: no cover - source-tree convenience
    sys.path.append(str(Path(__file__).resolve().parents[1]))
    from yahboomcar_nav.accept_dwa_candidate import (
        acceptance_checks,
        metric_paths,
        print_metric,
        select_profile_metric,
    )
    from yahboomcar_nav.metrics_utils import DEFAULT_METRICS_DIR, filter_by_route, load_metrics


TARGET_FILES = {
    "stable": "dwa_nav_params.yaml",
    "fast": "dwa_nav_params_fast.yaml",
}

BASELINE_PROFILES = {
    "stable": "dwa_stable",
    "fast": "dwa_fast",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Promote params/dwa_nav_params_candidate.yaml after acceptance checks."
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
        "--target",
        choices=sorted(TARGET_FILES.keys()),
        default="stable",
        help="Profile to update after acceptance.",
    )
    parser.add_argument(
        "--baseline",
        default=None,
        help="Baseline profile name substring. Defaults from --target.",
    )
    parser.add_argument(
        "--candidate",
        default="dwa_candidate",
        help="Candidate profile name substring.",
    )
    parser.add_argument(
        "--route",
        default=None,
        help="Only use metrics with this route_id for promotion acceptance.",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=3,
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
    parser.add_argument(
        "--candidate-file",
        default=None,
        help="Candidate YAML file. Defaults to params/dwa_nav_params_candidate.yaml.",
    )
    parser.add_argument(
        "--output",
        default=None,
        help="Override output YAML path. Mainly for dry-run validation and tests.",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="Actually write the promoted profile. Without this, only a dry-run is performed.",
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


def ensure_yaml(path):
    if yaml is None:
        raise RuntimeError("PyYAML is not available; cannot validate YAML profile")
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise RuntimeError("%s must contain a YAML mapping" % path)


def accepted(args):
    paths = metric_paths(args)
    if not paths:
        print("No metric files found. Run nav_test_monitor first.")
        return False

    baseline_name = args.baseline or BASELINE_PROFILES[args.target]
    metrics = load_metrics(paths)
    metrics = filter_by_route(metrics, args.route)
    if not metrics:
        print("No metric files matched route '%s'." % args.route)
        return False
    baseline, baseline_runs = select_profile_metric(metrics, baseline_name, args.trials)
    candidate, candidate_runs = select_profile_metric(metrics, args.candidate, args.trials)
    if baseline is None:
        print("No baseline metric found for '%s'." % baseline_name)
        return False
    if candidate is None:
        print("No candidate metric found for '%s'." % args.candidate)
        return False

    if args.trials > 1:
        print(
            "Using %d baseline run(s) and %d candidate run(s) for promotion acceptance."
            % (len(baseline_runs), len(candidate_runs))
        )
        if len(baseline_runs) < args.trials or len(candidate_runs) < args.trials:
            print("REJECT: not enough repeated runs for --trials %d." % args.trials)
            return False

    print_metric("baseline", baseline)
    print_metric("candidate", candidate)
    print("")
    print("Promotion checks:")
    checks = acceptance_checks(baseline, candidate, args)
    passed_all = True
    for passed, reason in checks:
        print("- %s: %s" % ("PASS" if passed else "FAIL", reason))
        passed_all = passed_all and passed
    return passed_all


def promote(args):
    package_root = find_package_root()
    params_dir = package_root / "params"
    candidate_file = Path(args.candidate_file) if args.candidate_file else params_dir / "dwa_nav_params_candidate.yaml"
    output_file = Path(args.output) if args.output else params_dir / TARGET_FILES[args.target]

    if not candidate_file.exists():
        raise RuntimeError("Candidate YAML does not exist: %s" % candidate_file)
    ensure_yaml(candidate_file)

    print("")
    print("Candidate YAML: %s" % candidate_file)
    print("Target YAML: %s" % output_file)

    if not args.yes:
        print("DRY-RUN: acceptance passed, but no file was written. Add --yes to promote.")
        return 0

    output_file.parent.mkdir(parents=True, exist_ok=True)
    if output_file.exists():
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup_file = output_file.with_name("%s.before_promote_%s" % (output_file.name, timestamp))
        shutil.copy2(str(output_file), str(backup_file))
        print("Backup YAML: %s" % backup_file)

    shutil.copy2(str(candidate_file), str(output_file))
    ensure_yaml(output_file)
    print("PROMOTED: candidate copied to %s" % output_file)
    return 0


def main():
    args = parse_args()
    if not accepted(args):
        print("")
        print("REJECT: candidate was not promoted.")
        return 2
    return promote(args)


if __name__ == "__main__":
    raise SystemExit(main())
