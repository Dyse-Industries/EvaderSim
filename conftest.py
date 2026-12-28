"""Collect the ROS node tests when pytest starts from the repo root in the ROS image."""

from pathlib import Path

import pytest

_ROS_TESTS = (
    "ros/src/evader_description/tests",
    "ros/src/evader_guidance/tests",
    "ros/src/evader_estimation/evader_estimation/tests",
    "ros/src/evader_operator/evader_operator/tests",
    "ros/src/evader_ros/tests",
)


def pytest_configure(config: pytest.Config) -> None:
    """Add the ROS node tests when this image provides them and no paths were given."""
    if config.args_source is not pytest.Config.ArgsSource.TESTPATHS:
        return
    if not Path("/opt/ros/jazzy").is_dir():
        return
    root = config.rootpath
    for rel in _ROS_TESTS:
        path = root / rel
        if path.is_dir():
            config.args.append(str(path))
