#!/usr/bin/env python
"""Beacon detector: IR frames to beacon pose in the camera frame."""

from setuptools import setup

setup(
    name="evadersim_perception",
    version="0.1.0",
    packages=["evadersim_perception"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evadersim_perception"]),
        ("share/evadersim_perception", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": ["beacon_detector = evadersim_perception.beacon_detector:main"]
    },
)
