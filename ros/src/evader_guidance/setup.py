#!/usr/bin/env python
"""UAV goal server: launch, hold at a pose or follow the car, land."""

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
            "uav_mission = evader_guidance.uav_mission:main",
        ]
    },
)
