"""Unit tests for RigidBodyNLRover (35-state asymmetric), derived RoverROM, TerrainSurface, and EKFs."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.estimation.ground import GroundSurface
from evader_py.estimation.rover_ekf import (
    FullRigidBodyRoverEkf,
    RoverEkf,
)
from evader_py.terrain import (
    AnalyticalTerrainSurface,
    FlatTerrainSurface,
    GroundSurfaceAdapter,
    SurfaceQueryResult,
    TerramechParams,
)
from evader_py.vehicles.rover import (
    IP,
    IQ,
    IV,
    IV_B,
    IX,
    IY,
    NDX_NL,
    NX,
    NX_NL,
    ChassisParams,
    DrivetrainParams,
    RigidBodyNLRover,
    RoverParams,
    SteeringParams,
    SuspensionParams,
    boxminus_nl,
    boxplus_nl,
    rpy_from_quat,
)


def test_surface_query_result_scalar_and_batch() -> None:
    """Flat, analytical, and GroundSurface adapters return well-formed SurfaceQueryResult."""
    flat = FlatTerrainSurface(z0=0.25)
    q_s = flat.query(np.array([1.0, 2.0]), fz_n=10.0, kappa=0.05)
    assert isinstance(q_s, SurfaceQueryResult)
    assert q_s.h == pytest.approx(0.25)
    assert q_s.z_effective == pytest.approx(0.25)
    assert q_s.normal.shape == (3,)
    np.testing.assert_allclose(q_s.normal, [0.0, 0.0, 1.0])
    assert q_s.thrust_n > 0.0
    assert q_s.drawbar_pull_n == pytest.approx(q_s.thrust_n - q_s.compaction_res_n)

    hill = AnalyticalTerrainSurface(lambda x, y: 0.1 * x - 0.05 * y)
    pts = np.zeros((4, 15, 2), dtype=float)
    pts[..., 0] = 2.0
    q_b = hill.query(pts, fz_n=np.full((4, 15), 12.0))
    assert isinstance(q_b.h, np.ndarray)
    assert q_b.h.shape == (4, 15)
    assert q_b.normal.shape == (4, 15, 3)
    np.testing.assert_allclose(q_b.grad[..., 0], 0.1, atol=1e-6)
    np.testing.assert_allclose(q_b.grad[..., 1], -0.05, atol=1e-6)

    gs = GroundSurface(order=1)
    adapter = GroundSurfaceAdapter(gs)
    assert adapter.query(np.array([0.0, 0.0])).confidence == 0.0
    for i in range(12):
        x, y = float(i - 5), float((i % 3) - 1)
        gs.add(x, y, 0.05 * x, sigma=0.05)
    q_g = adapter.query(np.array([2.0, 0.0]))
    assert q_g.confidence > 0.5
    assert q_g.h == pytest.approx(0.10, abs=1e-2)


def test_rigid_body_nl_rover_static_equilibrium_asymmetric_cg_and_springs() -> None:
    """at_rest finds true static equilibrium under asymmetric front/rear CG and L/R spring rates."""
    params = RoverParams(
        chassis=ChassisParams(
            mass_kg=5.0,
            l_f=0.12,  # front-heavy CG (l_f < l_r)
            l_r=0.22,
            y_mounts=(0.11, -0.15, -0.15, 0.11),  # left-shifted CG
        ),
        suspension=SuspensionParams(
            k_s=(900.0, 700.0, 650.0, 850.0),
            delta_0=(0.04, 0.04, 0.04, 0.04),
        ),
    )
    rover = RigidBodyNLRover(params, FlatTerrainSurface())
    x0 = rover.at_rest(1.0, -2.0, 0.3)
    assert x0.shape == (NX_NL,)

    # Front wheels carry higher static load than rear wheels because l_f < l_r
    _, aux = rover.dynamics(x0, np.zeros(2), return_aux=True)  # type: ignore[misc]
    fz = aux["fz_contact"]
    assert (fz[0] + fz[1]) > (fz[2] + fz[3])
    # Left wheels carry higher static load than right wheels because |y_left| < |y_right|
    assert (fz[0] + fz[3]) > (fz[1] + fz[2])

    # Holding zero command at equilibrium keeps displacement sub-millimeter and velocities near zero
    x1 = rover.step(x0, np.zeros(2), 0.1)
    np.testing.assert_allclose(x1[IP], x0[IP], atol=2e-4)
    np.testing.assert_allclose(x1[IV_B], 0.0, atol=2e-3)


def test_rigid_body_nl_rover_left_right_and_front_back_asymmetries() -> None:
    """L/R steering, L/R motor torque, and F/B throttle asymmetries produce distinct responses."""
    sym_params = RoverParams(
        steering=SteeringParams(
            max_steer_rad=0.25,
            gain_fwd_left=1.0,
            gain_fwd_right=1.0,
            gain_rev_left=1.0,
            gain_rev_right=1.0,
        ),
        drivetrain=DrivetrainParams(
            gain_fwd=1.0,
            gain_rev=1.0,
            torque_split=(0.25, 0.25, 0.25, 0.25),
        ),
    )
    sym_rover = RigidBodyNLRover(sym_params)
    x0 = sym_rover.at_rest()

    # 1. Symmetric straight-line drive stays on y = 0 with zero yaw
    x_str = x0.copy()
    for _ in range(15):
        x_str = sym_rover.step(x_str, np.array([0.0, 0.6]), 0.02)
    assert x_str[IP][0] > 0.05
    assert abs(x_str[IP][1]) < 1e-6
    assert abs(rpy_from_quat(x_str[IQ])[2]) < 1e-6

    # 2. Asymmetric L/R steering gain turns tighter left than right
    asym_steer = RoverParams(
        steering=SteeringParams(
            max_steer_rad=0.25,
            gain_fwd_left=1.6,
            gain_fwd_right=0.8,
            gain_rev_left=1.2,
            gain_rev_right=0.7,
        )
    )
    r_st = RigidBodyNLRover(asym_steer)
    xl, xr = r_st.at_rest(), r_st.at_rest()
    for _ in range(20):
        xl = r_st.step(xl, np.array([0.7, 0.6]), 0.02)
        xr = r_st.step(xr, np.array([-0.7, 0.6]), 0.02)
    yaw_l = abs(rpy_from_quat(xl[IQ])[2])
    yaw_r = abs(rpy_from_quat(xr[IQ])[2])
    assert yaw_l > 1.4 * yaw_r

    # 3. Asymmetric F/B drivetrain gain accelerates faster forward than reverse
    asym_fb = RoverParams(
        drivetrain=DrivetrainParams(gain_fwd=1.0, gain_rev=0.45, reverse=True),
    )
    r_fb = RigidBodyNLRover(asym_fb)
    xf, xrev = r_fb.at_rest(), r_fb.at_rest()
    for _ in range(20):
        xf = r_fb.step(xf, np.array([0.0, 0.8]), 0.02)
        xrev = r_fb.step(xrev, np.array([0.0, -0.8]), 0.02)
    assert xf[IV_B][0] > 1.5 * abs(xrev[IV_B][0])
    assert r_fb.params.top_speed_mps > 2.0 * r_fb.params.top_reverse_speed_mps

    # 4. Asymmetric L/R wheel torque induces yaw moment even at zero steering command
    asym_lr_drive = RoverParams(
        drivetrain=DrivetrainParams(
            k_torque=(
                2.2,
                0.8,
                0.8,
                2.2,
            ),  # stronger left wheels -> right-hand yaw moment (yaw < 0)
            torque_split=(0.25, 0.25, 0.25, 0.25),
        )
    )
    r_lrd = RigidBodyNLRover(asym_lr_drive)
    xd = r_lrd.at_rest()
    for _ in range(20):
        xd = r_lrd.step(xd, np.array([0.0, 0.8]), 0.02)
    assert rpy_from_quat(xd[IQ])[2] < -1e-3
    assert r_lrd.params.lateral_yaw_bias_per_m < 0.0


def test_derived_rom_tracks_rigid_body_nl_rover_and_couples_terrain() -> None:
    """Derived RoverROM tracks 35-state RigidBodyNLRover kinematics on flat and sloped terrain."""
    ramp = AnalyticalTerrainSurface(
        lambda x, _y: 0.05 * x,
        params=TerramechParams(rolling_res_coeff=0.0),
    )
    nl_rover = RigidBodyNLRover(RoverParams(), surface=ramp)
    rom = nl_rover.derive_rom()

    x35 = nl_rover.at_rest(0.0, 0.0, 0.0)
    x_rom = nl_rover.project_to_rom(x35)
    x_rom = rom.settle_on_surface(x_rom)

    cmd = np.array([0.25, 0.6], dtype=float)
    for _ in range(40):
        x35 = nl_rover.step(x35, cmd, 0.02)
        x_rom = rom.step(x_rom, cmd, 0.02)

    proj = nl_rover.project_to_rom(x35)
    # Both climb the +x ramp (z increases) and turn left (y > 0, yaw > 0)
    assert proj[2] > nl_rover.params.beacon_height_m + 0.02
    assert x_rom[2] > rom.params.beacon_height_m + 0.02
    assert proj[IY] > 0.03 and x_rom[IY] > 0.03
    assert np.hypot(proj[IX] - x_rom[IX], proj[IY] - x_rom[IY]) < 0.40


def test_manifold_boxplus_boxminus_and_full_35_ekf() -> None:
    """SO(3) x R^31 manifold retraction/inverse and FullRigidBodyRoverEkf pose update are consistent."""
    nl_rover = RigidBodyNLRover()
    x0 = nl_rover.at_rest(0.5, -0.5, 0.4)
    rng = np.random.default_rng(123)
    dx = rng.normal(0.0, 0.02, size=NDX_NL)
    x1 = boxplus_nl(x0, dx)
    dx_rec = boxminus_nl(x1, x0)
    np.testing.assert_allclose(dx_rec, dx, atol=1e-9)

    # Full 35-state EKF predict + lever-arm 6DoF beacon update
    ekf35 = FullRigidBodyRoverEkf(nl_rover)
    ekf35.reset(x0)
    u = np.array([0.2, 0.5], dtype=float)
    x_true = nl_rover.step(x0, u, 0.04)
    ekf35.predict(u, 0.04)
    tr_before = float(np.trace(ekf35.P[:6, :6]))
    z_bcn = nl_rover.beacon_pose(x_true)
    nis, accepted, innov = ekf35.update_pose(z_bcn)
    assert accepted is True
    assert math.isfinite(nis) and nis >= 0.0
    assert innov.shape == (6,)
    assert float(np.trace(ekf35.P[:6, :6])) < tr_before


def test_rover_ekf_terrain_coupling_reduces_vertical_and_tilt_uncertainty() -> None:
    """RoverEkf coupled to a TerrainSurface settles and shrinks z/roll/pitch covariance on coast."""
    hill = AnalyticalTerrainSurface(lambda x, y: 0.06 * x + 0.03 * y)
    nl_rover = RigidBodyNLRover(surface=hill)
    ekf = RoverEkf(nl_rover, surface=hill, use_rk4=True, couple_terrain=True)
    x0 = np.zeros(NX, dtype=float)
    x0[IV] = 1.5
    ekf.reset(x0, settle_terrain=True)
    assert ekf.x[2] == pytest.approx(nl_rover.params.beacon_height_m, abs=1e-6)
    p_z_init = float(ekf.P[2, 2])
    ekf.predict(np.array([0.0, 0.5]), 0.05)
    assert float(ekf.P[2, 2]) < p_z_init
    assert ekf.x[IX] > 0.05
    assert ekf.x[2] > nl_rover.params.beacon_height_m
