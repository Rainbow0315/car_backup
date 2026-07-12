"""Validate navigation profile files before robot testing."""

from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import List, Optional

try:
    import yaml
except ImportError:  # pragma: no cover - depends on the ROS image
    yaml = None


PROFILE_FILES = {
    "dwa": "dwa_nav_params.yaml",
    "dwa_fast": "dwa_nav_params_fast.yaml",
    "dwa_candidate": "dwa_nav_params_candidate.yaml",
    "teb": "teb_nav_params.yaml",
    "gmapping": "slam_gmapping.yaml",
}

ACTIVE_PARAM_FILES = [
    "dwa_nav_params.yaml",
    "dwa_nav_params_fast.yaml",
    "dwa_nav_params_candidate.yaml",
    "teb_nav_params.yaml",
    "rtabmap_nav_params.yaml",
    "slam_gmapping.yaml",
    "lds_2d.lua",
]

EXPECTED_LAUNCH_PARAMS = {
    "navigation_dwa_launch.py": "dwa_nav_params.yaml",
    "navigation_dwa_fast_launch.py": "dwa_nav_params_fast.yaml",
    "navigation_dwa_candidate_launch.py": "dwa_nav_params_candidate.yaml",
    "navigation_teb_launch.py": "teb_nav_params.yaml",
    "map_gmapping_a1_launch.py": "slam_gmapping.yaml",
    "map_gmapping_4ros_s2_launch.py": "slam_gmapping.yaml",
}

REQUIRED_NAV2_SECTIONS = [
    "amcl",
    "bt_navigator",
    "controller_server",
    "local_costmap",
    "global_costmap",
    "planner_server",
    "recoveries_server",
]

TYPO_KEYS = {
    "ontroller_frequency": "controller_frequency",
    "nabled": "enabled",
}


class Validator:
    def __init__(self, package_root: Path) -> None:
        self.package_root = package_root
        self.errors = []
        self.warnings = []

    def error(self, message: str) -> None:
        self.errors.append(message)

    def warn(self, message: str) -> None:
        self.warnings.append(message)

    def require(self, condition: bool, message: str) -> None:
        if not condition:
            self.error(message)

    def load_yaml(self, relative_path: str) -> dict:
        path = self.package_root / relative_path
        self.require(path.exists(), f"Missing file: {relative_path}")
        if not path.exists() or yaml is None:
            if yaml is None:
                self.error("PyYAML is not available; cannot parse profile YAML files")
            return {}

        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except Exception as exc:  # pragma: no cover - message is what matters here
            self.error(f"Invalid YAML in {relative_path}: {exc}")
            return {}

        self.require(isinstance(data, dict), f"{relative_path} must be a YAML mapping")
        return data if isinstance(data, dict) else {}


def find_package_root() -> Path:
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

    for parent in [Path.cwd(), *Path.cwd().parents]:
        candidate = parent / "jetson" / "code" / "yahboomcar_ws" / "src" / "yahboomcar_nav"
        if (candidate / "params").exists() and (candidate / "launch").exists():
            return candidate

    return source_root


def nested_get(data: dict, keys: List[str], default=None):
    current = data
    for key in keys:
        if not isinstance(current, dict) or key not in current:
            return default
        current = current[key]
    return current


def walk_keys(data, prefix: str = ""):
    if not isinstance(data, dict):
        return
    for key, value in data.items():
        path = f"{prefix}.{key}" if prefix else str(key)
        yield path, key, value
        yield from walk_keys(value, path)


def number(data: dict, keys: List[str]):
    value = nested_get(data, keys)
    return value if isinstance(value, (int, float)) else None


def nav_params(data: dict, node: str) -> dict:
    params = nested_get(data, [node, "ros__parameters"], {})
    return params if isinstance(params, dict) else {}


def costmap_params(data: dict, name: str) -> dict:
    params = nested_get(data, [name, name, "ros__parameters"], {})
    return params if isinstance(params, dict) else {}


def validate_common_nav2(validator: Validator, label: str, data: dict) -> None:
    for section in REQUIRED_NAV2_SECTIONS:
        validator.require(section in data, f"{label}: missing top-level section '{section}'")

    for path, key, _ in walk_keys(data):
        if key in TYPO_KEYS:
            validator.error(f"{label}: typo key '{path}', expected '{TYPO_KEYS[key]}'")

    controller = nav_params(data, "controller_server")
    follow_path = controller.get("FollowPath", {})
    validator.require("controller_frequency" in controller, f"{label}: missing controller_frequency")
    validator.require("progress_checker" in controller, f"{label}: missing progress_checker")
    validator.require("goal_checker" in controller, f"{label}: missing goal_checker")
    validator.require(isinstance(follow_path, dict), f"{label}: missing FollowPath planner params")

    local = costmap_params(data, "local_costmap")
    global_ = costmap_params(data, "global_costmap")
    local_radius = local.get("robot_radius")
    global_radius = global_.get("robot_radius")
    validator.require(local_radius == global_radius, f"{label}: local/global robot_radius mismatch")
    validator.require(isinstance(local.get("plugins"), list), f"{label}: local costmap plugins must be a list")
    validator.require(isinstance(global_.get("plugins"), list), f"{label}: global costmap plugins must be a list")

    for costmap_name, params in [("local_costmap", local), ("global_costmap", global_)]:
        plugins = params.get("plugins", [])
        for plugin_name in plugins:
            validator.require(
                plugin_name in params,
                f"{label}: {costmap_name} plugin '{plugin_name}' is listed but not configured",
            )


def validate_dwa_pair(validator: Validator, stable: dict, fast: dict) -> None:
    stable_controller = nav_params(stable, "controller_server")
    fast_controller = nav_params(fast, "controller_server")
    stable_follow = stable_controller.get("FollowPath", {})
    fast_follow = fast_controller.get("FollowPath", {})

    validator.require(
        number(fast, ["controller_server", "ros__parameters", "controller_frequency"])
        >= number(stable, ["controller_server", "ros__parameters", "controller_frequency"]),
        "dwa_fast: controller_frequency should be >= stable DWA",
    )
    validator.require(
        fast_follow.get("max_vel_x", 0) >= stable_follow.get("max_vel_x", 0),
        "dwa_fast: max_vel_x should be >= stable DWA",
    )
    validator.require(
        fast_follow.get("max_speed_xy", 0) >= stable_follow.get("max_speed_xy", 0),
        "dwa_fast: max_speed_xy should be >= stable DWA",
    )
    validator.require(
        fast_follow.get("vx_samples", 0) >= stable_follow.get("vx_samples", 0),
        "dwa_fast: vx_samples should be >= stable DWA",
    )


def validate_teb(validator: Validator, data: dict) -> None:
    follow = nested_get(data, ["controller_server", "ros__parameters", "FollowPath"], {})
    local = costmap_params(data, "local_costmap")
    global_ = costmap_params(data, "global_costmap")
    footprint_radius = follow.get("footprint_model.radius")

    validator.require(
        follow.get("plugin") == "teb_local_planner::TebLocalPlannerROS",
        "teb: FollowPath plugin must be teb_local_planner::TebLocalPlannerROS",
    )
    validator.require(
        footprint_radius == local.get("robot_radius") == global_.get("robot_radius"),
        "teb: footprint radius must match local/global robot_radius",
    )

    for name, params in [("local_costmap", local), ("global_costmap", global_)]:
        plugins = params.get("plugins", [])
        validator.require("voxel_layer" not in plugins, f"teb: {name} must not enable voxel_layer plugin")
        voxel = params.get("voxel_layer")
        if isinstance(voxel, dict):
            validator.require(voxel.get("enabled") is False, f"teb: {name} voxel_layer should stay disabled")


def validate_launch_files(validator: Validator) -> None:
    for launch_name, param_name in EXPECTED_LAUNCH_PARAMS.items():
        launch_path = validator.package_root / "launch" / launch_name
        param_path = validator.package_root / "params" / param_name
        validator.require(launch_path.exists(), f"Missing launch file: launch/{launch_name}")
        validator.require(param_path.exists(), f"Missing params file: params/{param_name}")
        if launch_path.exists():
            text = launch_path.read_text(encoding="utf-8", errors="replace")
            validator.require(
                param_name in text,
                f"launch/{launch_name} does not reference params/{param_name}",
            )


def validate_setup_install_list(validator: Validator) -> None:
    setup_path = validator.package_root / "setup.py"
    validator.require(setup_path.exists(), "Missing setup.py")
    if not setup_path.exists():
        return

    text = setup_path.read_text(encoding="utf-8", errors="replace")
    validator.require(
        "glob(os.path.join('params', '*.*'))" not in text
        and 'glob(os.path.join("params", "*.*"))' not in text,
        "setup.py must not install every params/*.* file",
    )
    for param_name in ACTIVE_PARAM_FILES:
        validator.require(
            (validator.package_root / "params" / param_name).exists(),
            f"Missing active params file: params/{param_name}",
        )
        validator.require(
            param_name in text,
            f"setup.py does not install active params file: {param_name}",
        )


def find_alias_file(package_root: Path) -> Optional[Path]:
    for parent in [package_root, *package_root.parents]:
        candidate = parent / "alias.txt"
        if candidate.exists():
            return candidate
    return None


def validate_aliases(validator: Validator) -> None:
    alias_file = find_alias_file(validator.package_root)
    if alias_file is None:
        validator.warn("alias.txt not found; skipped alias validation")
        return

    text = alias_file.read_text(encoding="utf-8", errors="replace")
    expected = {
        "n3": "navigation_dwa_launch.py",
        "n4": "navigation_teb_launch.py",
        "n5": "navigation_dwa_fast_launch.py",
        "n6": "navigation_dwa_candidate_launch.py",
        "m1": "map_gmapping_launch.py",
    }
    for alias, launch_name in expected.items():
        pattern = rf"alias\s+{re.escape(alias)}=.*{re.escape(launch_name)}"
        validator.require(
            re.search(pattern, text),
            f"alias.txt: missing alias {alias} for {launch_name}",
        )


def main() -> int:
    validator = Validator(find_package_root())
    profiles = {
        name: validator.load_yaml(f"params/{filename}")
        for name, filename in PROFILE_FILES.items()
    }

    for name in ["dwa", "dwa_fast", "dwa_candidate", "teb"]:
        validate_common_nav2(validator, name, profiles[name])

    validate_dwa_pair(validator, profiles["dwa"], profiles["dwa_fast"])
    validate_teb(validator, profiles["teb"])
    validate_launch_files(validator)
    validate_setup_install_list(validator)
    validate_aliases(validator)

    for warning in validator.warnings:
        print(f"WARN: {warning}")
    for error in validator.errors:
        print(f"ERROR: {error}")

    if validator.errors:
        print(f"FAILED: {len(validator.errors)} validation error(s)")
        return 1

    print(f"OK: navigation profiles validated in {validator.package_root}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
