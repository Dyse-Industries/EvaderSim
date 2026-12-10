"""Quad spawn request: the URDF Gazebo creates, the name the rest of the sim uses, and the
height that puts the legs on the ground.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from evadersim_py.gz import startup as gz_boot

MODELS = Path(__file__).resolve().parents[3] / "ros" / "src" / "evader_description" / "models"


def test_quad_request_names_quad_and_faces_north(monkeypatch: pytest.MonkeyPatch) -> None:
    """Heading 0 (north) is ENU yaw 90 deg, as the world include used to place it."""
    monkeypatch.setattr(gz_boot, "DESCRIPTION_MODELS", MODELS)
    req = gz_boot.entity_request("evadersim_quad", "quad", 0.0, 0.0, gz_boot.QUAD_SPAWN_Z_M, 0.0)
    assert 'name: "quad"' in req
    assert str(MODELS / "evadersim_quad" / "model.urdf") in req
    assert f"z: {math.sin(math.pi / 4)}" in req
    assert f"z: {gz_boot.QUAD_SPAWN_Z_M}" in req


def test_spawn_height_is_the_leg_bottom() -> None:
    """QUAD_SPAWN_Z_M equals the lowest leg collision point below base_link in the URDF."""
    path = MODELS / "evadersim_quad" / "model.urdf"
    if not path.is_file():
        pytest.skip(f"not in this tree: {path}")
    base = ET.parse(path).getroot().find("link[@name='base_link']")
    bottoms = [
        float(c.find("origin").get("xyz").split()[2])
        - float(c.find("geometry/cylinder").get("length")) / 2
        for c in base.findall("collision")
        if c.find("geometry/cylinder") is not None
    ]
    assert len(bottoms) == 4
    assert -min(bottoms) == pytest.approx(gz_boot.QUAD_SPAWN_Z_M, abs=1e-9)
