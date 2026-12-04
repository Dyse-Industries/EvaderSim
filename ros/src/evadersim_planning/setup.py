#!/usr/bin/env python
"""UAV goal server: launch, hold at a pose or follow the car, land."""

from setuptools import setup

setup(
    name="evadersim_planning",
    version="0.1.0",
    packages=["evadersim_planning"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evadersim_planning"]),
        ("share/evadersim_planning", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "uav_goal_server = evadersim_planning.uav_goal_server:main",
            "uav_setpoint_controller = evadersim_planning.uav_setpoint_controller:main",
        ]
    },
)
