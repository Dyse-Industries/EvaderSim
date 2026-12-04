"""Car process model (evader_py.process). Interface algebra, not a vehicle trial."""

import math
from dataclasses import replace

import numpy as np
import pytest

from evader_py.process import (
    DYNAMIC,
    EULER,
    Model,
    Parameters,
    delay_steps,
    lag_held,
    slew_from_mot_slewrate,
    wrap_angle,
)
from evader_py.scenes import sim_body_mass_placeholder

DT = 0.05


@pytest.fixture
def dynamic(parameters: Parameters) -> Model:
    """Dynamic chassis, forward Euler, 0.05 s, on the example parameters."""
    return Model(parameters, DT, DYNAMIC, EULER)


def test_example_parameters_provenance(parameters: Parameters) -> None:
    """Example and placeholder rows carry the status and source the scenes module sets."""
    assert parameters.status == "example"
    assert parameters.provenance, "the sim-model coefficients were not applied"
    rows = {row.name: row for row in parameters.records()}
    mass, mass_source = sim_body_mass_placeholder()
    assert parameters.mass == mass
    assert (rows["mass"].status, rows["mass"].source) == ("placeholder", mass_source)
    assert parameters.yaw_inertia == 0.1 and rows["yaw_inertia"].status == "placeholder"
    assert (parameters.lf, parameters.lr) == (0.16, 0.16)
    assert rows["lf"].status == rows["lr"].status == "placeholder"
    assert rows["lf"].source == rows["lr"].source, "the two axle distances do not share a source"
    placeholders = {name for name, row in rows.items() if row.status == "placeholder"}
    assert placeholders == {"mass", "yaw_inertia", "lf", "lr"}
    for name in ("cornering_front", "motor_gain", "steer_gain", "throttle_gain", "steer_delay"):
        assert (rows[name].status, rows[name].source) == ("example", parameters.source), name
    assert all(row.status in ("placeholder", "example") for row in rows.values())


def test_dynamic_coast(dynamic: Model) -> None:
    """A straight coast advances X by vx times dt and holds Y and steer."""
    nxt = dynamic.step(dynamic.initial(vx=2.0), (0.0, 0.0))
    i = dynamic.base_index
    assert abs(nxt[i["X"]] - 2.0 * DT) <= 1e-12, "straight coast did not advance X by vx*dt"
    assert abs(nxt[i["Y"]]) <= 1e-12, "straight coast moved Y"
    assert abs(nxt[i["delta"]]) <= 1e-12, "zero steer command moved the wheel"


def test_steer_delay_line(dynamic: Model) -> None:
    """A steer command waits out the delay line before it moves the wheel."""
    delta = dynamic.base_index["delta"]
    one = dynamic.step(dynamic.initial(vx=2.0), (0.2, 0.0))
    assert abs(one[delta]) <= 1e-12, "the first delayed steer command was applied early"
    two = dynamic.step(one, (0.2, 0.0))
    assert abs(two[delta]) <= 1e-12, "the second delayed steer command was applied early"
    three = dynamic.step(two, (0.2, 0.0))
    assert abs(three[delta] - 0.05) <= 1e-12, "the steer command did not leave the delay line"


def test_preloaded_throttle(dynamic: Model) -> None:
    """A preloaded throttle raises duty and then vx."""
    powered = dynamic.step(dynamic.initial(vx=2.0, preload=(0.0, 1.0)), (0.0, 1.0))
    assert powered[dynamic.base_index["duty"]] > 0.0, "a preloaded throttle did not raise duty"
    powered = dynamic.step(powered, (0.0, 1.0))
    assert powered[dynamic.base_index["vx"]] > 2.0, "throttle did not raise vx"


def test_dynamic_tire_model_refuses_zero_speed(dynamic: Model) -> None:
    """The dynamic tire model refuses a step at zero speed."""
    with pytest.raises(ValueError, match="singular"):
        dynamic.step(dynamic.initial(vx=0.0, vy=0.1), (0.0, 0.0))


def test_kinematic_steps(kinematic: Model, parameters: Parameters) -> None:
    """A kinematic coast advances X by v times dt and a held steer changes heading."""
    i = kinematic.base_index
    moved = kinematic.step(kinematic.initial(v=2.0, phi=0.0), (0.0, 0.0), longitudinal_accel=0.0)
    assert abs(moved[i["X"]] - 2.0 * DT) <= 1e-12, "kinematic coast did not advance X by v*dt"
    assert abs(moved[i["phi"]]) <= 1e-12, "kinematic coast changed heading"
    turning = kinematic.initial(v=2.0, delta=0.1, preload=(0.1, 0.0))
    turning = kinematic.step(turning, (0.1, 0.0), longitudinal_accel=0.0)
    assert turning[i["phi"]] > 0.0, "a held steer angle did not change heading"


def test_kinematic_from_rest(kinematic: Model, parameters: Parameters) -> None:
    """A parked kinematic step stays put, and accel follows force over mass unless overridden."""
    parked = kinematic.step(kinematic.initial(), (0.0, 0.0))
    assert abs(parked.get("v")) <= 1e-12 and abs(parked.get("X")) <= 1e-12, (
        "a parked kinematic step gained speed"
    )
    rest_jac = kinematic.jacobian_step(kinematic.initial(), (0.0, 0.0))
    assert rest_jac.shape == (kinematic.n, kinematic.n) and np.isfinite(rest_jac).all()
    powered_rest = kinematic.initial(duty=1.0, preload=(0.0, 1.0))
    forced = kinematic.step(powered_rest, (0.0, 1.0))
    assert abs(forced.get("v") - DT * parameters.motor_gain / parameters.mass) <= 1e-12, (
        "omitted accel did not follow force over mass"
    )
    overridden = kinematic.step(powered_rest, (0.0, 1.0), longitudinal_accel=0.0)
    assert abs(overridden.get("v")) <= 1e-12, "a passed accel did not override the force law"


def test_step_jacobian(dynamic: Model) -> None:
    """The coast Jacobian holds X, carries vx times dt, and shifts the steer delay line."""
    jac = dynamic.jacobian_step(dynamic.initial(vx=2.0), (0.0, 0.0))
    i, names = dynamic.base_index, dynamic.names
    assert jac.shape == (dynamic.n, dynamic.n)
    assert abs(jac[i["X"], i["X"]] - 1.0) <= 1e-9, "coast Jacobian does not hold X"
    assert abs(jac[i["X"], i["vx"]] - DT) <= 1e-9, "coast Jacobian does not carry vx*dt into X"
    assert abs(jac[names.index("steer_delay_0"), names.index("steer_delay_1")] - 1.0) <= 1e-9, (
        "the steer delay line is not a shift register"
    )


def test_command_jacobian(dynamic: Model) -> None:
    """A new command lands in the newest delay slot and does not move delta yet."""
    command_jac = dynamic.jacobian_command(dynamic.initial(vx=2.0), (0.2, 0.0))
    assert abs(command_jac[dynamic.base_index["delta"], 0]) <= 1e-9, (
        "a command still inside the delay moved delta"
    )
    assert abs(command_jac[dynamic.names.index("steer_delay_1"), 0] - 1.0) <= 1e-9, (
        "the new command did not land in the newest delay slot"
    )


def test_helpers() -> None:
    """Slew, delay length, and the held lag match the closed forms."""
    assert slew_from_mot_slewrate(0.0, 1.0) == math.inf, "MOT_SLEWRATE 0 did not disable the limit"
    assert abs(slew_from_mot_slewrate(100.0, 1.0) - 1.0) <= 1e-12
    steps, remainder = delay_steps(0.1, 0.05)
    assert steps == 2 and abs(remainder) <= 1e-12
    assert abs(lag_held(0.0, 1.0, 0.2, 0.2) - (1.0 - math.exp(-1.0))) <= 1e-12


def test_fine_euler_lag_approaches_exact_sample(parameters: Parameters) -> None:
    """Fine Euler steps approach the exact lag sample after one time constant."""
    fine = Model(replace(parameters, steer_delay=0.0, throttle_delay=0.0), 0.001, DYNAMIC, EULER)
    held = fine.initial(vx=2.0)
    for _ in range(200):
        held = fine.step(held, (1.0, 0.0))
    assert abs(held[fine.base_index["delta"]] - (1.0 - math.exp(-1.0))) <= 2e-3


def test_heading_is_not_wrapped_in_step(dynamic: Model) -> None:
    """Heading is not wrapped inside step."""
    phi = dynamic.base_index["phi"]
    spun = dynamic.step(dynamic.initial(vx=2.0, phi=3.0, omega=1.0), (0.0, 0.0))
    assert abs(spun[phi] - 3.05) <= 1e-12, "heading was wrapped inside step"
    assert abs(wrap_angle(spun[phi]) - wrap_angle(3.05)) <= 1e-12


def test_pacejka_tire_steps(parameters: Parameters) -> None:
    """A Pacejka tire takes a finite dynamic step at speed."""
    pacejka = replace(
        parameters, tire="pacejka", pacejka_front=(1.0, 1.0, 1.0), pacejka_rear=(1.0, 1.0, 1.0)
    )
    model = Model(pacejka, DT, DYNAMIC, EULER)
    model.step(model.initial(vx=2.0), (0.0, 0.0))


def test_parameter_validation(parameters: Parameters) -> None:
    """Zero mass and a missing constructor argument are rejected."""
    with pytest.raises(ValueError):
        replace(parameters, mass=0.0)
    with pytest.raises(TypeError):
        Parameters()  # type: ignore[call-arg]
