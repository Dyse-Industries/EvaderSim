#!/usr/bin/env python
"""Companion operator console package."""

from pathlib import Path

from setuptools import setup

package = "evader_operator"
_here = Path(__file__).resolve().parent

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml", "README.md"]),
        (
            f"share/{package}/launch",
            [str(p.relative_to(_here)) for p in (_here / "launch").glob("*.launch.py")],
        ),
        (
            f"share/{package}/maps",
            [str(p.relative_to(_here)) for p in (_here / package / "maps").glob("*.toml")],
        ),
        (
            f"share/{package}/page",
            [
                str(p.relative_to(_here))
                for p in (_here / package / "page").glob("*")
                if p.is_file()
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    options={"build": {"executable": "/usr/bin/env python"}},
    entry_points={
        "console_scripts": [
            "operator_bridge = evader_operator.operator_bridge:main",
            "fpv = evader_operator.fpv:main",
        ]
    },
)
