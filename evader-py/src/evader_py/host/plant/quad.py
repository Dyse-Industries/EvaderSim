#!/usr/bin/env python
"""Quad plant: ENU velocity and yaw-rate command to a body pose and a camera pose.

Design: ``documentation/simulation/quad-plant-design.md``. First-order velocity
and yaw-rate tracking with one time constant, thrust along acceleration plus
drag plus gravity, tilt capped. Two poses: the plant pose is a label; the
reported pose adds navigation error and is the only pose a user or the filter
reads. Coefficients are ``example``. No ROS.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from evader_py.estimation.defaults import bore_camera
from evader_py.estimation.ekf_measurement import camera_in_map
from evader_py.geom.pinhole_frames import rodrigues

GRAVITY = 9.80665


@dataclass(frozen=True)
class QuadParameters:
    """Example lag, drag, tilt cap, and the status of those numbers."""

    tau_s: float = 0.5  # example: velocity and yaw-rate lag
    drag_per_m: float = 0.0  # example: c_d, a_drag = c_d |v| v
    max_tilt_rad: float = math.radians(30.0)  # example: not read from ANGLE_MAX
    status: str = "example"


@dataclass(frozen=True)
class NavigationError:
    """Error applied on the wire to the reported pose. All example; default none."""

    attitude_bias_std_rad: float = 0.0
    attitude_noise_rad: float = 0.0
    position_noise_m: float = 0.0


@dataclass
class QuadState:
    """Position, velocity, yaw, yaw rate, and acceleration of the plant."""

    position: np.ndarray
    velocity: np.ndarray
    yaw: float
    yaw_rate: float
    accel: np.ndarray


@dataclass(frozen=True)
class Pose:
    """Position, map-from-body rotation, velocity, and yaw."""

    position: np.ndarray
    rotation: np.ndarray  # map from body
    velocity: np.ndarray
    yaw: float


class Plant:
    """First-order velocity and yaw-rate plant, with a plant pose and a reported pose."""

    def __init__(
        self,
        parameters: QuadParameters,
        position: np.ndarray,
        yaw: float = 0.0,
        error: NavigationError = NavigationError(),
        rng: np.random.Generator | None = None,
    ) -> None:
        """Store the parameters and start from the given position, yaw, and navigation error."""
        self.parameters = parameters
        self.error = error
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self.state = QuadState(
            np.asarray(position, dtype=float).copy(), np.zeros(3), float(yaw), 0.0, np.zeros(3)
        )
        self.attitude_bias = self.rng.normal(0.0, error.attitude_bias_std_rad, 3)

    def step(self, velocity_cmd: np.ndarray, yaw_rate_cmd: float, dt: float) -> None:
        """Track the velocity and yaw-rate command for one step of length ``dt``."""
        s, p = self.state, self.parameters
        cmd = np.asarray(velocity_cmd, dtype=float).reshape(3)
        s.accel = (cmd - s.velocity) / p.tau_s
        s.velocity = s.velocity + s.accel * dt
        s.position = s.position + s.velocity * dt
        s.yaw_rate += (float(yaw_rate_cmd) - s.yaw_rate) / p.tau_s * dt
        s.yaw = math.remainder(s.yaw + s.yaw_rate * dt, 2.0 * math.pi)

    def rotation(self) -> np.ndarray:
        """Map from body. Body z along thrust, body x the yaw heading projected normal to it."""
        s, p = self.state, self.parameters
        vh = np.array([s.velocity[0], s.velocity[1], 0.0])
        thrust = s.accel + p.drag_per_m * np.linalg.norm(vh) * vh + np.array([0.0, 0.0, GRAVITY])
        horizontal = np.linalg.norm(thrust[:2])
        if thrust[2] <= 0.0 or math.atan2(horizontal, thrust[2]) > p.max_tilt_rad:
            scale = math.tan(p.max_tilt_rad) * GRAVITY / max(horizontal, 1e-12)
            thrust = np.array([thrust[0] * scale, thrust[1] * scale, GRAVITY])
        z = thrust / np.linalg.norm(thrust)
        heading = np.array([math.cos(s.yaw), math.sin(s.yaw), 0.0])
        x = heading - (heading @ z) * z
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def plant_pose(self) -> Pose:
        """Pose of the plant, without navigation error."""
        s = self.state
        return Pose(s.position.copy(), self.rotation(), s.velocity.copy(), s.yaw)

    def reported_pose(self) -> Pose:
        """Plant pose plus navigation error. The only pose users and the filter read."""
        e = self.error
        true = self.plant_pose()
        turn = self.attitude_bias + self.rng.normal(0.0, e.attitude_noise_rad, 3)
        rotation = rodrigues(turn) @ true.rotation
        position = true.position + self.rng.normal(0.0, e.position_noise_m, 3)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        return Pose(position, rotation, true.velocity.copy(), yaw)


def camera(pose: Pose) -> tuple[np.ndarray, np.ndarray]:
    """Bore camera center and map-from-optical rotation on a body pose."""
    return camera_in_map(pose.position, pose.rotation, bore_camera())


def tilt_rad(pose: Pose) -> float:
    """Angle between body z and map up, in radians."""
    return math.acos(max(-1.0, min(1.0, float(pose.rotation[2, 2]))))


QUAD_DEFAULT_BASE = "quad_first_order_v1"


def quad_descriptor(
    params: QuadParameters,
    nav_error: NavigationError,
    *,
    base: str = QUAD_DEFAULT_BASE,
) -> dict:
    """Build the ``quad`` descriptor from ``QuadParameters`` and ``NavigationError``."""
    return {
        "name": "quad",
        "base": base,
        "params": {
            "tau_s": float(params.tau_s),
            "drag_per_m": float(params.drag_per_m),
            "max_tilt_rad": float(params.max_tilt_rad),
        },
        "noise": {
            "attitude_bias_std_rad": float(nav_error.attitude_bias_std_rad),
            "attitude_noise_rad": float(nav_error.attitude_noise_rad),
            "position_noise_m": float(nav_error.position_noise_m),
        },
    }


def quad_from_descriptor(desc: dict) -> tuple[QuadParameters, NavigationError]:
    """Validate and convert a ``quad`` descriptor to ``(QuadParameters, NavigationError)``."""
    p = desc["params"]
    n = desc["noise"]
    qp = QuadParameters(
        tau_s=float(p["tau_s"]),
        drag_per_m=float(p["drag_per_m"]),
        max_tilt_rad=float(p["max_tilt_rad"]),
    )
    ne = NavigationError(
        attitude_bias_std_rad=float(n["attitude_bias_std_rad"]),
        attitude_noise_rad=float(n["attitude_noise_rad"]),
        position_noise_m=float(n["position_noise_m"]),
    )
    return qp, ne


def save_quad(
    params: QuadParameters,
    nav_error: NavigationError,
    path: object,
    *,
    base: str = QUAD_DEFAULT_BASE,
) -> dict:
    """Write ``models/quad.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = quad_descriptor(params, nav_error, base=base)
    write_descriptor(desc, Path(path))
    return desc


def load_quad(path: object) -> tuple[QuadParameters, NavigationError, dict]:
    """Read and validate ``(QuadParameters, NavigationError, descriptor)`` from ``models/quad.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    qp, ne = quad_from_descriptor(desc)
    return qp, ne, desc
