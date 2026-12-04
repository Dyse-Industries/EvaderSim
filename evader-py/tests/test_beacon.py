"""Beacon solver on one captured sim frame.

OpenCV up to 4.12 returns P3P poses that miss these points by over 3 px, so the detector never
accepts a pose. The companion image runs this test at build time, so that OpenCV fails the build.
"""
import json
import os

import cv2
import numpy as np

from evader_py.scenes import SIM_LED_LAYOUT_BODY, SIM_LED_TRIANGLES
from evadersim_perception import beacon

FRAME = json.load(open(os.path.join(os.path.dirname(__file__), "data", "beacon_centroids.json")))


def test_solves_captured_frame():
    sol = beacon.solve_beacon(np.array(FRAME["centroids_px"]), SIM_LED_LAYOUT_BODY, np.array(FRAME["K"]),
                              np.zeros(5), SIM_LED_TRIANGLES, 3.0, 1.0, len(SIM_LED_LAYOUT_BODY), 12)
    assert sol is not None, f"no pose with OpenCV {cv2.__version__}"
    low, high = FRAME["range_m"]
    assert low < float(np.linalg.norm(sol[1])) < high, f"range with OpenCV {cv2.__version__}"


def test_quaternion_round_trip():
    angle = 0.7
    R = np.array([[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0], [0.0, 0.0, 1.0]])
    assert np.allclose(beacon.quat_to_matrix(*beacon.quat_xyzw(R)), R)
