#!/usr/bin/env python
"""Car estimator: beacon observations and UAV pose to car pose in the map frame."""

from setuptools import setup

setup(
    name="evadersim_estimation",
    version="0.1.0",
    packages=["evadersim_estimation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evadersim_estimation"]),
        ("share/evadersim_estimation", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={"console_scripts": ["ugv_estimator = evadersim_estimation.ugv_estimator:main"]},
)
