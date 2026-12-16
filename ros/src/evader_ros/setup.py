#!/usr/bin/env python
"""Shared ROS edge for the companion nodes."""

from setuptools import setup

setup(
    name="evader_ros",
    version="0.1.0",
    packages=["evader_ros"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evader_ros"]),
        ("share/evader_ros", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
)
