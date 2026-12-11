"""Analytical rover Jacobians against a central-difference step."""

import numpy as np

from evader_py.vehicles.rover import IYAW, NU, NX, CommandSlew, Rover


def test_rover_jacobians() -> None:
    """Discrete F and G match a central difference of ``Rover.step``."""
    rover = Rover()
    x = np.array([1.0, -2.0, 0.3, 0.05, 0.12, 0.7, 2.5, 0.25])
    u = np.array([0.4, 0.6])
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
        u_raw = np.array([0.3, 0.7]) + rng.normal(0.0, 0.25, size=NU)
        u_slewed = slew.push(u_raw)
        assert np.all(np.abs(u_slewed - u_prev) <= max_step)
        u_prev = u_slewed

        x = rover.step(x, u_slewed, dt)
        assert np.all(np.isfinite(x))
        assert -np.pi <= x[IYAW] < np.pi

    # Net forward progress and right/left turn under positive mean throttle/steer
    assert np.hypot(x[0], x[1]) > 1.0
    assert x[IYAW] != 0.0

    # Non-positive rate_per_s disables slew limiting (pass-through)
    slew_off = CommandSlew(rate_per_s=0.0, dt=dt)
    u_jump = np.array([-0.8, 0.9])
    np.testing.assert_allclose(slew_off.push(u_jump), u_jump)
