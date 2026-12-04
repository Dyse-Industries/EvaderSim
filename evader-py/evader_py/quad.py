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
from typing import Optional, Tuple

import numpy as np

from evader_py.geometry import rodrigues
from evader_py.measurement import camera_in_map
from evader_py.scenes import bore_camera

GRAVITY = 9.80665


@dataclass(frozen=True)
class QuadParameters:
    tau_s: float = 0.5                       # example: velocity and yaw-rate lag
    drag_per_m: float = 0.0                  # example: c_d, a_drag = c_d |v| v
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
    position: np.ndarray
    velocity: np.ndarray
    yaw: float
    yaw_rate: float
    accel: np.ndarray


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    rotation: np.ndarray           # map from body
    velocity: np.ndarray
    yaw: float


class Plant:
    def __init__(self, parameters: QuadParameters, position, yaw: float = 0.0,
                 error: NavigationError = NavigationError(), rng: Optional[np.random.Generator] = None):
        self.parameters = parameters
        self.error = error
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self.state = QuadState(np.asarray(position, dtype=float).copy(), np.zeros(3), float(yaw), 0.0, np.zeros(3))
        self.attitude_bias = self.rng.normal(0.0, error.attitude_bias_std_rad, 3)

    def step(self, velocity_cmd, yaw_rate_cmd: float, dt: float) -> None:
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


def camera(pose: Pose) -> Tuple[np.ndarray, np.ndarray]:
    """Bore camera center and map-from-optical rotation on a body pose."""
    return camera_in_map(pose.position, pose.rotation, bore_camera())


def tilt_rad(pose: Pose) -> float:
    return math.acos(max(-1.0, min(1.0, float(pose.rotation[2, 2]))))


def self_check() -> None:
    """Algebra on example coefficients. Not a fit to any quad."""
    p = QuadParameters(tau_s=0.5)
    dt = 0.001
    plant = Plant(p, (0.0, 0.0, 15.0))
    for _ in range(int(round(p.tau_s / dt))):
        plant.step((1.0, 0.0, 0.0), 0.0, dt)
    if abs(plant.state.velocity[0] - (1.0 - math.exp(-1.0))) > 2e-3:
        raise AssertionError(f"velocity after one tau {plant.state.velocity[0]:.4f}, expected {1 - math.exp(-1):.4f}")
    plant.state.velocity[:] = 0.0
    plant.state.accel = np.array([2.0, 0.0, 0.0])
    tilt = tilt_rad(plant.plant_pose())
    if abs(tilt - math.atan(2.0 / GRAVITY)) > 1e-9:
        raise AssertionError("tilt is not atan(a/g)")
    if plant.plant_pose().rotation[0, 2] <= 0.0:
        raise AssertionError("body up should lean toward the acceleration")
    plant.state.accel = np.array([50.0, 0.0, 0.0])
    if abs(tilt_rad(plant.plant_pose()) - p.max_tilt_rad) > 1e-9:
        raise AssertionError("tilt cap")
    rep, true = plant.reported_pose(), plant.plant_pose()
    if not (np.allclose(rep.position, true.position) and np.allclose(rep.rotation, true.rotation)):
        raise AssertionError("zero navigation error changed the reported pose")
    level = Plant(p, (0.0, 0.0, 15.0), yaw=0.0)
    if not np.allclose(level.plant_pose().rotation, np.eye(3)):
        raise AssertionError("level hover at yaw 0 should be the identity")
    print("quad self_check passed")
