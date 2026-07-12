#!/usr/bin/env python3
"""Static checks for the OpenFlex VLA base workflow.

The no-map base workflow keeps FAST-LIO odom in the odom frame, records
episode-relative observations, uses episode-local pose actions by default, and
tracks /vla/base_path through the configured base tracking launch path.
"""

from __future__ import annotations

import re
from pathlib import Path


OPENFLEX_VLA_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = OPENFLEX_VLA_DIR.parents[1]

FOLLOWER_CONFIG = (
    WORKSPACE_ROOT
    / "src/openarmx/openarmx_vla/lerobot_robot_openflex_follower_ros2"
    / "lerobot_robot_openflex_follower_ros2/config.py"
)
LEADER_CONFIG = (
    WORKSPACE_ROOT
    / "src/openarmx/openarmx_vla/lerobot_teleoperator_openflex_leader_ros2"
    / "lerobot_teleoperator_openflex_leader_ros2/config.py"
)


def check(condition: bool, message: str, failures: list[str]) -> None:
    status = "OK" if condition else "FAIL"
    print(f"[{status}] {message}")
    if not condition:
        failures.append(message)


def read_default(config_path: Path, field_name: str) -> str | None:
    text = config_path.read_text(encoding="utf-8")
    pattern = rf"^\s*{re.escape(field_name)}:\s*[^=]+=\s*([^\n#]+)"
    match = re.search(pattern, text, flags=re.MULTILINE)
    if match is None:
        return None
    value = match.group(1).strip()
    if value.startswith(("'", '"')) and value.endswith(("'", '"')):
        return value[1:-1]
    return value


def main() -> int:
    failures: list[str] = []

    follower_odom = read_default(FOLLOWER_CONFIG, "odom_topic")
    leader_odom = read_default(LEADER_CONFIG, "odom_topic")
    follower_relative_odom = read_default(FOLLOWER_CONFIG, "relative_odom")
    follower_base_action_mode = read_default(FOLLOWER_CONFIG, "base_action_mode")
    leader_base_action_mode = read_default(LEADER_CONFIG, "base_action_mode")
    follower_coordinate_mode = read_default(FOLLOWER_CONFIG, "base_path_coordinate_mode")
    leader_coordinate_mode = read_default(LEADER_CONFIG, "base_path_coordinate_mode")
    follower_path_frame = read_default(FOLLOWER_CONFIG, "base_path_frame_id")

    check(follower_odom == "/fastlio2/lio_odom", "follower odom_topic is /fastlio2/lio_odom", failures)
    check(leader_odom == "/fastlio2/lio_odom", "leader odom_topic is /fastlio2/lio_odom", failures)
    check(follower_relative_odom == "True", "follower uses episode-relative odom", failures)
    check(follower_base_action_mode == "pose", "follower base_action_mode is pose", failures)
    check(leader_base_action_mode == "pose", "leader base_action_mode is pose", failures)
    check(
        follower_coordinate_mode == "episode_local",
        "follower default base_path_coordinate_mode is episode_local",
        failures,
    )
    check(
        leader_coordinate_mode == "episode_local",
        "leader default base_path_coordinate_mode is episode_local",
        failures,
    )
    check(
        follower_coordinate_mode == leader_coordinate_mode,
        "follower/leader base_path_coordinate_mode match",
        failures,
    )
    check(follower_path_frame == "odom", "base_path_frame_id is odom", failures)

    fast_livo_bridge = (
        ROOT
        / "src/chassis/mapping_localization_layer/fast_livo/config/bridge_navigation.yaml"
    )
    bridge_text = fast_livo_bridge.read_text(encoding="utf-8")
    check("world_frame: odom" in bridge_text, "FAST-LIVO bridge world_frame is odom", failures)
    check("body_frame: base_link" in bridge_text, "FAST-LIVO bridge body_frame is base_link", failures)
    check("publish_tf: true" in bridge_text, "FAST-LIVO bridge publishes odom->base_link TF in record mode", failures)

    integrated_controllers = ROOT / "src/openarmx_integrated/openarmx_integrated_bringup/config/integrated_controllers.yaml"
    controllers_text = integrated_controllers.read_text(encoding="utf-8")
    check("enable_odom_tf: false" in controllers_text, "integrated chassis controller does not also publish odom TF", failures)

    path_bridge_launch = (
        ROOT
        / "src/chassis/navigation_layer/swerve_navigation/launch/vla_base_path_tracking.launch.py"
    )
    launch_text = path_bridge_launch.read_text(encoding="utf-8")
    check('default_value="/fastlio2/lio_odom"' in launch_text, "VLA path bridge default odom is /fastlio2/lio_odom", failures)
    check('"strict_frame_check"' in launch_text, "VLA path bridge exposes strict_frame_check", failures)

    print()
    if failures:
        print("OpenFlex VLA base config check failed:")
        for item in failures:
            print(f"  - {item}")
        return 1

    print("OpenFlex VLA base config check passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
