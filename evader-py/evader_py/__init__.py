#!/usr/bin/env python
"""Algorithms and analysis for the core evasion system.

``Model.step`` is the process. ``pixel_measurement`` is one camera frame.
``predict`` and ``correct_pixels`` are the filter. The notebooks under
``evader-py/notebooks`` exercise the process and the measurement.
The ROS node that calls the filter is ``ugv_estimator``.
"""

from evader_py.ekf import Estimate, correct_pixels, correct_pose, predict
from evader_py.measurement import (
    NoMeasurement,
    PixelUpdate,
    beacon_pose,
    pixel_measurement,
    pose_correction,
    predict_pixels,
)
from evader_py.process import Model, Parameters, State

__all__ = [
    "Estimate",
    "Model",
    "NoMeasurement",
    "Parameters",
    "PixelUpdate",
    "State",
    "beacon_pose",
    "correct_pixels",
    "correct_pose",
    "pixel_measurement",
    "pose_correction",
    "predict",
    "predict_pixels",
]
