"""Analytical rover Jacobians against a central-difference step."""

import numpy as np
import pytest

from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    IV,
    IYAW,
    IZ,
    NU,
    NX,
    CommandSlew,
    Rover,
    RoverParams,
)


@pytest.mark.parametrize(
    "x,u",
    [
        (np.array([1.0, -2.0, 0.3, 0.05, 0.12, 0.7, 2.5, 0.25]), np.array([0.4, 0.6])),
        (np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]), np.array([0.0, 0.5])),
        (np.array([-3.0, 4.0, 1.2, -0.1, -0.25, -1.5, -1.2, -0.4]), np.array([-0.8, -0.3])),
    ],
)
def test_rover_jacobians(x: np.ndarray, u: np.ndarray) -> None:
    """Discrete F and G match a central difference of ``Rover.step``."""
    rover = Rover()
    dt = 0.002
    eps = 1e-6

    F, G_mat = rover.linearize(x, u, dt)

    F_num = np.zeros_like(F)
    for i in range(NX):
        dx = np.zeros(NX)
        dx[i] = eps
        F_num[:, i] = (rover.step(x + dx, u, dt) - rover.step(x - dx, u, dt)) / (2 * eps)

    G_num = np.zeros_like(G_mat)
    for j in range(NU):
        du = np.zeros(NU)
        du[j] = eps
        G_num[:, j] = (rover.step(x, u + du, dt) - rover.step(x, u - du, dt)) / (2 * eps)

    np.testing.assert_allclose(F, F_num, atol=1e-4)
    np.testing.assert_allclose(G_mat, G_num, atol=1e-4)


def test_rover_pose_noisy_throttle_steer() -> None:
    """Slewed commands are clamped to the rate limit."""
    rng = np.random.default_rng(42)
    rover = Rover()
    dt = 0.02
    rate_per_s = 2.0
    slew = CommandSlew(rate_per_s=rate_per_s, dt=dt)

    x = np.zeros(NX)
    u_prev = np.zeros(NU)
    max_step = rate_per_s * dt + 1e-12

    for _ in range(100):
        u_raw = rng.normal(0.0, 0.25, size=NU)
        u_slewed = slew.push(u_raw)
        assert np.all(np.abs(u_slewed - u_prev) <= max_step)
        u_prev = u_slewed

        x = rover.step(x, u_slewed, dt)
        assert np.all(np.isfinite(x))
        assert -np.pi <= x[IYAW] < np.pi

    # Zero-mean AWGN should leave pose near zero
    np.testing.assert_allclose(x[:6], 0.0, atol=0.3)

    # Non-positive rate_per_s disables slew limiting (pass-through)
    slew_off = CommandSlew(rate_per_s=0.0, dt=dt)
    u_jump = np.array([-0.8, 0.9])
    np.testing.assert_allclose(slew_off.push(u_jump), u_jump)


@pytest.mark.parametrize("reverse", [True, False])
@pytest.mark.parametrize("u", [[-2.0, -2.0], [2.0, 2.0], [-0.5, 0.5], [0.0, -0.3]])
def test_rover_clip_input_properties(reverse: bool, u: list[float]) -> None:
    """Verify rover input clipping invariants."""
    rover = Rover(RoverParams(reverse=reverse))
    u_c = rover.clip_input(np.asarray(u, dtype=float))
    assert -1.0 <= u_c[0] <= 1.0
    min_throttle = -1.0 if reverse else 0.0
    assert min_throttle <= u_c[1] <= 1.0


@pytest.mark.parametrize("dt", [0.005, 0.02, 0.05])
def test_rover_step_invariants_and_slope_sign(dt: float) -> None:
    """Verify rover step invariants and slope sign."""
    rng = np.random.default_rng(123)
    rover = Rover()

    for _ in range(20):
        x = np.array(
            [
                rng.uniform(-50.0, 50.0),
                rng.uniform(-50.0, 50.0),
                rng.uniform(-10.0, 10.0),
                rng.uniform(-np.pi, np.pi),
                rng.uniform(-0.5, 0.5),
                rng.uniform(-np.pi, np.pi),
                rng.uniform(-4.0, 4.0),
                rng.uniform(-0.6, 0.6),
            ]
        )
        u = rng.uniform(-2.0, 2.0, size=NU)
        x_next = rover.step(x, u, dt)
        assert np.all(np.isfinite(x_next))
        for idx in (IROLL, IPITCH, IYAW):
            assert -np.pi <= x_next[idx] < np.pi

    # Nose-up pitch opposes forward velocity via gravity and climbs when v > 0
    x_up = np.zeros(NX)
    x_up[IPITCH] = 0.2
    x_up[IV] = 1.0
    dx = rover.dynamics(x_up, np.zeros(NU))
    assert dx[IZ] > 0.0
    assert dx[IV] < -1.0 / rover.params.speed_time_constant_s * x_up[IV]

    # Slew-rate invariant across random jumps
    rate = 1.5
    slew = CommandSlew(rate_per_s=rate, dt=dt)
    u_prev = np.zeros(NU)
    for _ in range(50):
        u_raw = rng.uniform(-2.0, 2.0, size=NU)
        u_out = slew.push(u_raw)
        assert np.all(np.abs(u_out - u_prev) <= rate * dt + 1e-12)
        u_prev = u_out
