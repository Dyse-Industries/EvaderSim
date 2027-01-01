"""Tests for named prior terrain map loading and terramechanic surface evaluation."""

from __future__ import annotations

import numpy as np
import pytest
from pydantic import ValidationError

from evader_py.terrain import (
    ParameterizedTerramechanicSurface,
    TerramechanicParams,
    load_terrain,
    load_terrain_params,
)


def test_load_flat_terrain() -> None:
    """Flat terrain returns zero height and unit-z surface normals."""
    surface = load_terrain("flat")
    xy = np.array([[0.0, 0.0], [1.5, -2.0]])
    z, n_g = surface.height_and_normal(xy)
    np.testing.assert_allclose(z, 0.0)
    np.testing.assert_allclose(n_g, [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]], atol=1e-9)


def test_load_hills_terrain() -> None:
    """Hills terrain matches expected amplitude and unit-length normals."""
    surface = load_terrain("hills")
    xy = np.array([[0.5 * np.pi, 0.0], [0.0, 0.0]])
    z, n_g = surface.height_and_normal(xy)
    np.testing.assert_allclose(z, [0.1, 0.0], atol=1e-9)
    np.testing.assert_allclose(np.linalg.norm(n_g, axis=-1), 1.0, atol=1e-9)


def test_load_slope_terrain() -> None:
    """Slope terrain climbs along +x at the angle in its file and is level along y."""
    surface = load_terrain("slope")
    z, n_g = surface.height_and_normal(np.array([[1.0, 0.0], [-2.0, 3.0]]))
    angle = np.radians(surface.params.slope_deg)
    np.testing.assert_allclose(z, np.tan(angle) * np.array([1.0, -2.0]), atol=1e-9)
    np.testing.assert_allclose(n_g, [[-np.sin(angle), 0.0, np.cos(angle)]] * 2, atol=1e-9)


def test_json_round_trip() -> None:
    """Terrain parameters and surfaces round-trip through JSON."""
    params = load_terrain_params("hills")
    rebuilt = TerramechanicParams.model_validate_json(params.model_dump_json())
    assert rebuilt == params

    surface = ParameterizedTerramechanicSurface.from_json(params.model_dump_json())
    z, _ = surface.height_and_normal(np.array([0.5 * np.pi, 0.0]))
    assert z == pytest.approx(0.1)


def test_missing_terrain_raises() -> None:
    """Loading an unknown terrain name raises FileNotFoundError."""
    with pytest.raises(FileNotFoundError, match="no terrain model 'does_not_exist'"):
        load_terrain("does_not_exist")


def test_terrain_values_come_only_from_a_file() -> None:
    """Parameters built without a terrain file have no values to fall back on."""
    with pytest.raises(ValidationError, match="Field required"):
        TerramechanicParams()
