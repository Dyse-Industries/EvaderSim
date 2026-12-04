"""Beacon solver on one captured sim frame.

OpenCV up to 4.12 returns P3P poses that miss these points by over 3 px, so the detector never
accepts a pose. The companion image runs this test at build time, so that OpenCV fails the build.
"""

import json
from pathlib import Path

import cv2
import numpy as np

from evader_py.scenes import SIM_LED_LAYOUT_BODY, SIM_LED_TRIANGLES
from evadersim_perception import beacon

FRAME = json.loads((Path(__file__).parent / "data" / "beacon_centroids.json").read_text())


def test_solves_captured_frame() -> None:
    """Accept a pose on the captured frame and a range inside the recorded band."""
    sol = beacon.solve_beacon(
        np.array(FRAME["centroids_px"]),
        SIM_LED_LAYOUT_BODY,
        np.array(FRAME["K"]),
        np.zeros(5),
        SIM_LED_TRIANGLES,
        beacon.SolveLimits(3.0, 1.0, len(SIM_LED_LAYOUT_BODY), 12),
    )
    assert sol is not None, f"no pose with OpenCV {cv2.__version__}"
    low, high = FRAME["range_m"]
    assert low < float(np.linalg.norm(sol[1])) < high, f"range with OpenCV {cv2.__version__}"


def test_quaternion_round_trip() -> None:
    """A yaw quaternion converts back to the same rotation matrix."""
    angle = 0.7
    R = np.array(
        [[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0], [0.0, 0.0, 1.0]]
    )
    assert np.allclose(beacon.quat_to_matrix(*beacon.quat_xyzw(R)), R)
