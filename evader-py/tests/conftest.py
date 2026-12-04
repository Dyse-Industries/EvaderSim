"""Shared fixtures for the evader-py tests.

The tests check algebra on the package's example and placeholder values. None of them is a
vehicle trial, and no result here is a set verdict.
"""
import os
import sys

import numpy as np
import pytest

from evader_py.process import KINEMATIC, RK2, Model
from evader_py.scenes import bore_camera, example_parameters

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# The beacon solver still lives in the ROS perception package (it moves into evader-py later).
# The package is pure Python and OpenCV, so the tests import it from the source tree.
_PERCEPTION = os.path.join(REPO, "ros", "src", "evadersim_perception")
if os.path.isdir(_PERCEPTION) and _PERCEPTION not in sys.path:
    sys.path.insert(0, _PERCEPTION)


def repo_file(*parts):
    """Path of a file outside evader-py, or a skip when it is not in this checkout.

    The companion image copies only evader-py and the ROS packages, so checks that read the
    Gazebo model or the launch config skip there and run on a full checkout.
    """
    path = os.path.join(REPO, *parts)
    if not os.path.exists(path):
        pytest.skip(f"{os.path.join(*parts)} is not in this checkout")
    return path


@pytest.fixture
def parameters():
    return example_parameters()


@pytest.fixture
def kinematic(parameters):
    """The process the node builds: kinematic chassis, rk2, 0.05 s."""
    return Model(parameters, 0.05, KINEMATIC, RK2)


@pytest.fixture
def bore():
    return bore_camera()


@pytest.fixture
def nadir(bore):
    """Bore camera pose 15 m above the map origin, looking straight down."""
    return np.array([0.0, 0.0, 15.0]), bore.rotation_body_from_optical
