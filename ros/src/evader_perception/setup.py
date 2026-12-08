#!/usr/bin/env python
"""Perception nodes: beacon detector."""

from setuptools import setup

setup(
    name="evader_perception",
    version="0.1.0",
    packages=["evader_perception"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evader_perception"]),
        ("share/evader_perception", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "beacon_detector = evader_perception.beacon_detector:main",
            "bore_debug_view = evader_perception.bore_debug_view:main",
            "pose_reprojection = evader_perception.pose_reprojection:main",
        ]
    },
)
