#!/usr/bin/env python
"""Vehicle description node and parameter client."""

from setuptools import setup

setup(
    name="evader_description",
    version="0.1.0",
    packages=["evader_description"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/evader_description"]),
        ("share/evader_description", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "description_node = evader_description.node:main",
        ]
    },
)
