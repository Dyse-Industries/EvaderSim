"""Analytical rover Jacobians against a central-difference step."""

import numpy as np
import pytest

from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    ISTEER,
    IV,
    IV_LAG,
    IYAW,
    IZ,
    NU,
    NX,
    CommandSlew,
    Rover,
    RoverParams,
)


def test_body_command_signs_and_scale() -> None:
    """Steer is positive left, and the yaw rate flips sign in reverse."""
    p = RoverParams()
    rover = Rover(p)
    vx, vy, wz = rover.body_command(np.array([0.5, 0.4]))
    assert vx == pytest.approx(0.4 * p.top_speed_mps)
    assert vy == 0.0
    steer_rad = 0.5 * p.max_steer_rad * p.steer_gain_fwd
    assert wz == pytest.approx(vx * np.tan(steer_rad) / p.wheelbase_m)
    vx_rev, _, wz_rev = rover.body_command(np.array([0.5, -0.4]))
    assert vx_rev == pytest.approx(-vx)
    assert wz_rev < 0.0 < wz


@pytest.mark.parametrize(
    "x,u",
    [
        (np.array([1.0, -2.0, 0.3, 0.05, 0.12, 0.7, 2.5, 0.25, 0.4]), np.array([0.4, 0.6])),
        (np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.2]), np.array([0.0, 0.5])),
        (np.array([-3.0, 4.0, 1.2, -0.1, -0.25, -1.5, -1.2, -0.4, -0.3]), np.array([-0.8, -0.3])),
    ],
)
def test_rover_jacobians(x: np.ndarray, u: np.ndarray) -> None:
    """Discrete F and G match a central difference of ``Rover.step``."""
    rover = Rover()
    dt = 0.001
    eps = 1e-6

    # Exact continuous-time Jacobian check
    A, _B = rover.continuous_jacobians(x, u)
    A_num = np.zeros_like(A)
    for i in range(NX):
        dx = np.zeros(NX)
        dx[i] = eps
        A_num[:, i] = (rover.dynamics(x + dx, u) - rover.dynamics(x - dx, u)) / (2 * eps)
    np.testing.assert_allclose(A, A_num, atol=1e-7)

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
                rng.uniform(-1.0, 1.0),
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


def test_rover_jacobians_with_delay_accel_and_steer_limits() -> None:
    """Analytical F and G match central differences when delay, accel limit, and steer limits are active."""
    params = RoverParams(
        speed_delay_s=0.30,
        max_accel_mps2=2.0,
        steer_rate_max_rad_s=1.5,
        steer_deadzone=0.1,
    )
    rover = Rover(params)
    x = np.array([1.0, -2.0, 0.1, 0.02, 0.05, 0.6, 1.2, 0.1, 0.3], dtype=float)
    u = np.array([0.45, 0.7], dtype=float)
    dt = 0.001
    eps = 1e-6

    # Exact continuous-time Jacobian check
    A, _B = rover.continuous_jacobians(x, u)
    A_num = np.zeros_like(A)
    for i in range(NX):
        dx = np.zeros(NX)
        dx[i] = eps
        A_num[:, i] = (rover.dynamics(x + dx, u) - rover.dynamics(x - dx, u)) / (2 * eps)
    np.testing.assert_allclose(A, A_num, atol=1e-7)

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


def test_speed_delay_accel_saturation_and_steer_limits() -> None:
    """Speed delay lags initial response; accel/steer limits bound rates; deadzone flattens zero."""
    base = Rover(RoverParams())
    delayed = Rover(
        RoverParams(
            speed_delay_s=0.35,
            max_accel_mps2=1.5,
            steer_rate_max_rad_s=1.0,
            steer_deadzone=0.15,
        )
    )
    x0 = np.zeros(NX)
    u_step = np.array([0.8, 1.0], dtype=float)

    # Speed delay reduces immediate acceleration relative to delay-free model
    x_base = base.step(x0, u_step, 0.1)
    x_del = delayed.step(x0, u_step, 0.1)
    assert x_del[IV_LAG] > 0.0
    assert x_del[IV] < x_base[IV]

    # Accel and steer rate caps hold even under full stick reversal
    x_fast = np.zeros(NX)
    x_fast[IV] = 2.0
    x_fast[IV_LAG] = -1.0
    dx = delayed.dynamics(x_fast, np.array([-1.0, -1.0]))
    assert abs(dx[IV]) <= 1.5 + 1e-9
    assert abs(dx[ISTEER]) <= 1.0 + 1e-9

    # Small steering stick inside deadzone produces much smaller steer rate than full stick
    dx_small = delayed.dynamics(x0, np.array([0.05, 0.0]))
    dx_full = delayed.dynamics(x0, np.array([1.0, 0.0]))
    assert abs(dx_small[ISTEER]) < 0.05 * abs(dx_full[ISTEER])


@pytest.mark.parametrize(
    "v,u_steer",
    [
        (1.5, 0.6),
        (1.5, -0.6),
        (-1.5, 0.6),
        (-1.5, -0.6),
        (0.03, 0.02),
        (-0.04, -0.02),
    ],
)
def test_fwd_rev_steer_gain_jacobians_and_ilqr_consistency(v: float, u_steer: float) -> None:
    """Forward/reverse steer gain blend matches central differences and iLQR vectorized helpers."""
    from evader_py.vehicles.rover_dynamics import _batch_linearize, _rk4_step

    params = RoverParams(
        max_steer_rad=0.52,
        steer_gain_fwd=0.90,
        steer_gain_rev=0.60,
        steer_time_constant_s=0.08,
    )
    rover = Rover(params)
    x = np.array([0.5, -1.0, 0.1, 0.0, 0.02, 0.4, v, 0.1, 0.2], dtype=float)
    u = np.array([u_steer, 0.3 if v >= 0 else -0.3], dtype=float)
    dt = 0.001
    eps = 1e-6

    # Exact continuous-time Jacobian check (both A and B)
    A, B = rover.continuous_jacobians(x, u)
    A_num = np.zeros_like(A)
    for i in range(NX):
        dx = np.zeros(NX)
        dx[i] = eps
        A_num[:, i] = (rover.dynamics(x + dx, u) - rover.dynamics(x - dx, u)) / (2 * eps)
    B_num = np.zeros_like(B)
    for j in range(NU):
        du = np.zeros(NU)
        du[j] = eps
        B_num[:, j] = (rover.dynamics(x, u + du) - rover.dynamics(x, u - du)) / (2 * eps)
    np.testing.assert_allclose(A, A_num, atol=1e-7)
    np.testing.assert_allclose(B, B_num, atol=1e-7)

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

    # Verify iLQR scalar RK4 and batch linearization agree with Rover
    x_step = rover.step(x, u, 0.02)
    x_rk4 = _rk4_step(rover, x, u, 0.02)
    np.testing.assert_allclose(x_rk4, x_step, atol=1e-4)
    F_b, G_b = _batch_linearize(rover, np.vstack([x, x_step]), u[None, :], dt)
    np.testing.assert_allclose(F_b[0], F, atol=1e-5)
    np.testing.assert_allclose(G_b[0], G_mat, atol=1e-5)
