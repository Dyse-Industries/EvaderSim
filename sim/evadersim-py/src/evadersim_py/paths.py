"""Installed sim assets and the path the Gazebo and ROS images use."""

from pathlib import Path

CONTAINER_ASSETS = "/opt/evadersim/assets"


def assets_dir() -> Path:
    """Directory of worlds, models, and SITL params shipped with this package."""
    return Path(__file__).resolve().parent / "assets"
