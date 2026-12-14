#!/usr/bin/env python
"""Quad and rover goal servers, and the quad setpoint controller."""

from setuptools import setup

setup(
    name="evader_guidance",
    version="0.1.0",
    packages=["evader_guidance"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evader_guidance"]),
        ("share/evader_guidance", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "uav_goal_server = evader_guidance.uav_goal_server:main",
            "uav_setpoint_controller = evader_guidance.uav_setpoint_controller:main",
            "ugv_goal_server = evader_guidance.ugv_goal_server:main",
        ]
    },
)
