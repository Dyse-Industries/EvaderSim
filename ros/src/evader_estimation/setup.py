#!/usr/bin/env python
"""Rover estimator: beacon observations and UAV pose to rover pose in the map frame."""

from setuptools import setup

setup(
    name="evader_estimation",
    version="0.1.0",
    packages=["evader_estimation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evader_estimation"]),
        ("share/evader_estimation", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "evader_estimator = evader_estimation.evader_estimator:main",
            "rover_autopilot_relay = evader_estimation.rover_autopilot_relay:main",
            "quad_autopilot_relay = evader_estimation.quad_autopilot_relay:main",
            "companion_health = evader_estimation.companion_health:main",
            "foxglove_debug = evader_estimation.foxglove_debug:main",
        ]
    },
)
