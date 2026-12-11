#!/usr/bin/env python
"""Planar car model for the EvaderSim estimator.

A command is a steering value and a throttle value in the units of the
parameter gains. Each command is delayed, scaled, and lagged. The chassis
then sees the achieved steer angle and the achieved motor command. The
chassis is either the single-track model or the kinematic bicycle model.
The caller chooses. This module does not choose the tire model, the switch
speed, the sample time, or the integrator.

The state origin is the center of gravity. Map X and map Y are the ground
plane, and heading is measured from X toward Y. In the estimator's ENU map,
X is east and Y is north.

Base defaults are zero or empty, and ``Parameters()`` fails its checks.
``ExampleParameters`` in ``evader_py.estimation.defaults`` is the coefficient set:
sim-model values replace the round numbers wherever the sim model has them.
On the kinematic chassis,
an omitted longitudinal acceleration is the dynamic force law divided by mass.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from evader_py.geom.param_provenance import Record, format_records
from evader_py.geom.pinhole_frames import numerical_jacobian

DYNAMIC = "dynamic"
KINEMATIC = "kinematic"
EULER = "euler"
RK2 = "rk2"
LINEAR = "linear"
PACEJKA = "pacejka"

# Both chassis layouts start with the pose so a measurement can read it
# without knowing which chassis is in use.
DYNAMIC_STATES: tuple[tuple[str, str, str], ...] = (
    ("X", "m", "CG position along map X"),
    ("Y", "m", "CG position along map Y"),
    ("phi", "rad", "heading of body x, from map X toward map Y"),
    ("vx", "m/s", "CG velocity along body x"),
    ("vy", "m/s", "CG velocity along body y"),
    ("omega", "rad/s", "yaw rate"),
    ("delta", "rad", "achieved front-wheel angle"),
    ("duty", "1", "achieved motor command"),
)
KINEMATIC_STATES: tuple[tuple[str, str, str], ...] = (
    ("X", "m", "CG position along map X"),
    ("Y", "m", "CG position along map Y"),
    ("phi", "rad", "heading of body x, from map X toward map Y"),
    ("v", "m/s", "CG speed"),
    ("delta", "rad", "achieved front-wheel angle"),
    ("duty", "1", "achieved motor command"),
)


@dataclass(frozen=True)
class State:
    """One process vector and the names of its columns.

    ``values`` is float64 and is copied on construction. Indexing reads
    ``values``.
    """

    names: tuple[str, ...]
    values: np.ndarray

    def __post_init__(self) -> None:
        """Copy the values into a float64 vector with one entry per name."""
        values = np.asarray(self.values, dtype=float).reshape(-1).copy()
        if values.size != len(self.names):
            raise ValueError(f"state has {values.size} values and {len(self.names)} names")
        object.__setattr__(self, "names", tuple(self.names))
        object.__setattr__(self, "values", values)

    def __getitem__(self, key: int | slice) -> Any:
        """Return one element or a slice of the state vector."""
        return self.values[key]

    def index(self, name: str) -> int:
        """Return the column of a named state."""
        try:
            return self.names.index(name)
        except ValueError as exc:
            raise KeyError(name) from exc

    def get(self, name: str) -> float:
        """Return one named state as a float."""
        return float(self.values[self.index(name)])


_PARAMETER_NAMES = (
    "mass",
    "yaw_inertia",
    "lf",
    "lr",
    "cornering_front",
    "cornering_rear",
    "motor_gain",
    "motor_speed_gain",
    "rolling_resistance",
    "drag",
    "steer_gain",
    "steer_offset",
    "steer_time_constant",
    "steer_delay",
    "throttle_gain",
    "throttle_offset",
    "throttle_deadzone",
    "throttle_slew",
    "throttle_time_constant",
    "throttle_delay",
    "tire",
)
_STATUSES = ("unmeasured", "placeholder", "example", "specified")


def _normalize_provenance(
    provenance: tuple[tuple[str, str, str], ...],
) -> tuple[tuple[str, str, str], ...]:
    """Copy provenance rows, rejecting an unknown, duplicate, or empty entry."""
    marks: list[tuple[str, str, str]] = []
    seen: set[str] = set()
    for item in provenance:
        if len(item) != 3:
            raise ValueError("provenance entries are (name, status, source)")
        name, mark_status, mark_source = item
        if name not in _PARAMETER_NAMES:
            raise ValueError(f"unknown provenance name {name}")
        if name in seen:
            raise ValueError(f"duplicate provenance for {name}")
        if mark_status not in _STATUSES:
            raise ValueError("status must be unmeasured, placeholder, example, or specified")
        if not isinstance(mark_source, str) or not mark_source:
            raise ValueError(f"provenance source for {name} is empty")
        seen.add(name)
        marks.append((name, mark_status, mark_source))
    return tuple(marks)


def _check_scalar_bounds(parameters: Parameters) -> None:
    """Reject a non-finite mass, length, lag, delay, deadzone, or slew limit."""
    positive = {
        "mass": parameters.mass,
        "yaw_inertia": parameters.yaw_inertia,
        "lf": parameters.lf,
        "lr": parameters.lr,
        "steer_time_constant": parameters.steer_time_constant,
        "throttle_time_constant": parameters.throttle_time_constant,
    }
    for name, value in positive.items():
        if not np.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and positive, got {value}")
    for name, value in (
        ("steer_delay", parameters.steer_delay),
        ("throttle_delay", parameters.throttle_delay),
        ("throttle_deadzone", parameters.throttle_deadzone),
    ):
        if not np.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be finite and non-negative, got {value}")
    if not (
        math.isinf(parameters.throttle_slew)
        or (np.isfinite(parameters.throttle_slew) and parameters.throttle_slew > 0.0)
    ):
        raise ValueError("throttle_slew must be positive or inf (inf means no rate limit)")


def _check_tire_coefficients(parameters: Parameters) -> None:
    """Reject cornering stiffness or a Pacejka triple the selected tire cannot use."""
    if parameters.tire == LINEAR:
        for name, value in (
            ("cornering_front", parameters.cornering_front),
            ("cornering_rear", parameters.cornering_rear),
        ):
            if not np.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive for a linear tire")
    else:
        for name, triple in (
            ("pacejka_front", parameters.pacejka_front),
            ("pacejka_rear", parameters.pacejka_rear),
        ):
            if triple is None or len(triple) != 3 or not all(np.isfinite(v) for v in triple):
                raise ValueError(f"{name} must be a finite (B, C, D) triple for a Pacejka tire")


@dataclass(frozen=True)
class Parameters:
    """Every coefficient the dynamics read.

    ``status`` and ``source`` are the default on every row of ``records``.
    ``provenance`` overrides named rows as ``(name, status, source)``.
    ``example`` is a demonstration number, ``placeholder`` a number copied
    from the sim model, and ``specified`` a number the caller is supplying.
    Nothing here is marked measured.
    """

    mass: float = 0.0
    yaw_inertia: float = 0.0
    lf: float = 0.0
    lr: float = 0.0
    cornering_front: float = 0.0
    cornering_rear: float = 0.0
    motor_gain: float = 0.0
    motor_speed_gain: float = 0.0
    rolling_resistance: float = 0.0
    drag: float = 0.0
    steer_gain: float = 0.0
    steer_offset: float = 0.0
    steer_time_constant: float = 0.0
    steer_delay: float = 0.0
    throttle_gain: float = 0.0
    throttle_offset: float = 0.0
    throttle_deadzone: float = 0.0
    throttle_slew: float = 0.0
    throttle_time_constant: float = 0.0
    throttle_delay: float = 0.0
    tire: str = ""
    status: str = ""
    source: str = ""
    pacejka_front: tuple[float, float, float] | None = None
    pacejka_rear: tuple[float, float, float] | None = None
    provenance: tuple[tuple[str, str, str], ...] = ()

    def __post_init__(self) -> None:
        """Reject a coefficient set the dynamics cannot integrate."""
        if self.tire not in (LINEAR, PACEJKA):
            raise ValueError("tire must be 'linear' or 'pacejka'")
        if self.status not in _STATUSES:
            raise ValueError("status must be unmeasured, placeholder, example, or specified")
        object.__setattr__(self, "provenance", _normalize_provenance(self.provenance))
        _check_scalar_bounds(self)
        _check_tire_coefficients(self)

    def records(self) -> list[Record]:
        """One provenance row per coefficient the dynamics read."""
        slew = self.throttle_slew
        slew_text = "inf" if math.isinf(slew) else f"{slew:g}"
        rows = [
            ("mass", self.mass, "kg", "rigid-body mass m"),
            ("yaw_inertia", self.yaw_inertia, "kg m^2", "yaw inertia Iz"),
            ("lf", self.lf, "m", "CG to front axle"),
            ("lr", self.lr, "m", "CG to rear axle"),
            (
                "cornering_front",
                self.cornering_front,
                "N/rad",
                "front cornering stiffness C_alpha,f",
            ),
            ("cornering_rear", self.cornering_rear, "N/rad", "rear cornering stiffness C_alpha,r"),
            ("motor_gain", self.motor_gain, "N per duty", "motor force slope Cm1"),
            (
                "motor_speed_gain",
                self.motor_speed_gain,
                "N s/m per duty",
                "motor force speed slope Cm2",
            ),
            ("rolling_resistance", self.rolling_resistance, "N", "rolling resistance Cr"),
            ("drag", self.drag, "N s^2/m^2", "quadratic drag Cd"),
            ("steer_gain", self.steer_gain, "rad per command", "command to wheel angle"),
            ("steer_offset", self.steer_offset, "rad", "wheel-angle bias"),
            ("steer_time_constant", self.steer_time_constant, "s", "steering lag Tc"),
            ("steer_delay", self.steer_delay, "s", "steering pure delay tau"),
            ("throttle_gain", self.throttle_gain, "duty per command", "command to motor duty"),
            ("throttle_offset", self.throttle_offset, "duty", "motor-command bias"),
            (
                "throttle_deadzone",
                self.throttle_deadzone,
                "command",
                "commands inside this band map to zero",
            ),
            ("throttle_slew", slew_text, "duty/s", "limit on |d(duty)/dt|; inf is no limit"),
            ("throttle_time_constant", self.throttle_time_constant, "s", "throttle lag Tc"),
            ("throttle_delay", self.throttle_delay, "s", "throttle pure delay tau"),
            ("tire", self.tire, "", "linear or pacejka"),
        ]
        marked = {name: (status, source) for name, status, source in self.provenance}
        return [
            Record(
                name,
                value if isinstance(value, str) else f"{value:g}",
                unit,
                *marked.get(name, (self.status, self.source)),
                meaning,
            )
            for name, value, unit, meaning in rows
        ]

    def describe(self) -> str:
        """The record table and each distinct source line."""
        rows = self.records()
        sources: list[str] = []
        for row in rows:
            if row.source not in sources:
                sources.append(row.source)
        return "\n".join([format_records(rows), *sources])


def slew_from_mot_slewrate(mot_slewrate: float, full_scale: float) -> float:
    """Convert ArduPilot ``MOT_SLEWRATE`` to a duty rate.

    A parameter value of 0 disables the limiter. A value of 100 lets the
    output traverse ``full_scale`` in one second. ``full_scale`` is the duty
    span the caller uses for that output.
    """
    if mot_slewrate < 0.0 or full_scale <= 0.0:
        raise ValueError("MOT_SLEWRATE must be non-negative and full_scale positive")
    if mot_slewrate == 0.0:
        return math.inf
    return (mot_slewrate / 100.0) * full_scale


def wrap_angle(angle: float) -> float:
    """Map an angle into (-pi, pi].

    ``Model.step`` does not call this. Heading in the state stays continuous
    so a filter can difference it.
    """
    return math.atan2(math.sin(angle), math.cos(angle))


def lag_held(value: float, target: float, dt: float, time_constant: float) -> float:
    """Exact sample of a first-order lag held at ``target`` for ``dt``.

    ``Model.step`` does not use this. Euler and RK2 integrate the lag with
    the chassis. This is the closed form those integrators approach as the
    step shrinks: ``target + (value - target) * exp(-dt / time_constant)``.
    """
    if dt < 0.0 or time_constant <= 0.0:
        raise ValueError("dt must be non-negative and the time constant positive")
    return target + (value - target) * math.exp(-dt / time_constant)


def delay_steps(delay_s: float, dt: float) -> tuple[int, float]:
    """Whole sample periods that hold ``delay_s``, and the leftover seconds.

    The leftover is ``n * dt - delay_s``. A nonzero leftover means the sample
    time does not divide the delay.
    """
    if delay_s < 0.0 or dt <= 0.0:
        raise ValueError("delay must be non-negative and dt positive")
    steps = round(delay_s / dt)
    return steps, steps * dt - delay_s


# Speed (m/s) over which rolling resistance and drag reach their full value. Below it they
# fade to zero through tanh, so a car at rest is not pushed backwards.
RESISTANCE_SPEED_SCALE = 0.2


def longitudinal_force(vx: float, duty: float, parameters: Parameters) -> float:
    """Rear longitudinal force from the motor command.

    Sign-safe in both directions: the motor's speed term always opposes the speed
    (``|duty|``), and rolling resistance plus drag always oppose the motion
    (``tanh(vx / RESISTANCE_SPEED_SCALE)``), at negative speed and at rest too.
    """
    return (
        parameters.motor_gain * duty
        - parameters.motor_speed_gain * vx * abs(duty)
        - math.tanh(vx / RESISTANCE_SPEED_SCALE)
        * (parameters.rolling_resistance + parameters.drag * vx * vx)
    )


def slip_angles(
    vx: float, vy: float, omega: float, delta: float, parameters: Parameters
) -> tuple[float, float]:
    """Front and rear slip angles. Undefined at zero longitudinal speed."""
    if vx == 0.0 or not np.isfinite(vx):
        raise ValueError("dynamic tire model is singular at zero longitudinal speed")
    alpha_f = -math.atan2(omega * parameters.lf + vy, vx) + delta
    alpha_r = math.atan2(omega * parameters.lr - vy, vx)
    return alpha_f, alpha_r


def lateral_forces(alpha_f: float, alpha_r: float, parameters: Parameters) -> tuple[float, float]:
    """Front and rear lateral force from the slip angles and the tire model."""
    if parameters.tire == LINEAR:
        return -parameters.cornering_front * alpha_f, -parameters.cornering_rear * alpha_r
    bf, cf, df = parameters.pacejka_front
    br, cr, dr = parameters.pacejka_rear
    front = df * math.sin(cf * math.atan(bf * alpha_f))
    rear = dr * math.sin(cr * math.atan(br * alpha_r))
    return front, rear


def dynamic_derivative(state: np.ndarray, parameters: Parameters) -> np.ndarray:
    """Chassis derivative for the single-track model. Actuator rates are zero here."""
    index = _state_index(DYNAMIC_STATES)
    phi = state[index["phi"]]
    vx = state[index["vx"]]
    vy = state[index["vy"]]
    omega = state[index["omega"]]
    delta = state[index["delta"]]
    duty = state[index["duty"]]
    alpha_f, alpha_r = slip_angles(vx, vy, omega, delta, parameters)
    force_f, force_r = lateral_forces(alpha_f, alpha_r, parameters)
    force_x = longitudinal_force(vx, duty, parameters)
    out = np.zeros(len(DYNAMIC_STATES))
    out[index["X"]] = vx * math.cos(phi) - vy * math.sin(phi)
    out[index["Y"]] = vx * math.sin(phi) + vy * math.cos(phi)
    out[index["phi"]] = omega
    out[index["vx"]] = (
        force_x - force_f * math.sin(delta) + parameters.mass * vy * omega
    ) / parameters.mass
    out[index["vy"]] = (
        force_r + force_f * math.cos(delta) - parameters.mass * vx * omega
    ) / parameters.mass
    out[index["omega"]] = (
        force_f * parameters.lf * math.cos(delta) - force_r * parameters.lr
    ) / parameters.yaw_inertia
    return out


def kinematic_derivative(
    state: np.ndarray, longitudinal_accel: float, parameters: Parameters
) -> np.ndarray:
    """Kinematic bicycle derivative. ``longitudinal_accel`` is along the velocity."""
    if not np.isfinite(longitudinal_accel):
        raise ValueError("kinematic model needs a finite longitudinal acceleration")
    index = _state_index(KINEMATIC_STATES)
    phi = state[index["phi"]]
    speed = state[index["v"]]
    delta = state[index["delta"]]
    if math.cos(delta) <= 0.0:
        raise ValueError("kinematic steer angle must stay inside (-pi/2, pi/2)")
    beta = math.atan((parameters.lr / (parameters.lf + parameters.lr)) * math.tan(delta))
    out = np.zeros(len(KINEMATIC_STATES))
    out[index["X"]] = speed * math.cos(phi + beta)
    out[index["Y"]] = speed * math.sin(phi + beta)
    out[index["phi"]] = speed / parameters.lr * math.sin(beta)
    out[index["v"]] = longitudinal_accel
    return out


class Model:
    """Discrete process ``x_{k+1} = step(x_k, u_k)`` for one chassis and one sample time.

    ``u`` is ``(steer_command, throttle_command)`` in the units of the parameter
    gains. Pure delay is a shift register of those commands, oldest first, and
    the command that has finished the delay is the lag target for the step.
    The sample time is a zero-order hold on that target.

    ``method`` is ``euler`` or ``rk2``. Both integrate the coupled chassis and
    actuator derivative. The choice is the caller's.

    On the kinematic chassis, an omitted ``longitudinal_accel`` is
    ``longitudinal_force`` of the achieved speed and throttle, divided by
    mass. A passed value overrides. Zero speed is a normal kinematic step.
    """

    def __init__(self, parameters: Parameters, dt: float, chassis: str, method: str) -> None:
        """Store the chassis, the integrator, and the delay-line lengths."""
        if chassis not in (DYNAMIC, KINEMATIC):
            raise ValueError("chassis must be 'dynamic' or 'kinematic'")
        if method not in (EULER, RK2):
            raise ValueError("method must be 'euler' or 'rk2'")
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self.parameters = parameters
        self.dt = float(dt)
        self.chassis = chassis
        self.method = method
        layout = DYNAMIC_STATES if chassis == DYNAMIC else KINEMATIC_STATES
        self.base_states = layout
        self.base_index = _state_index(layout)
        self.n_base = len(layout)
        self.n_steer, self.steer_delay_remainder_s = delay_steps(parameters.steer_delay, dt)
        self.n_throttle, self.throttle_delay_remainder_s = delay_steps(
            parameters.throttle_delay, dt
        )

    @property
    def names(self) -> tuple[str, ...]:
        """Chassis names followed by the steer and throttle delay columns."""
        names = [name for name, _unit, _meaning in self.base_states]
        names.extend(f"steer_delay_{i}" for i in range(self.n_steer))
        names.extend(f"throttle_delay_{i}" for i in range(self.n_throttle))
        return tuple(names)

    @property
    def n(self) -> int:
        """Length of the state vector, including the delay lines."""
        return len(self.names)

    @property
    def actuator_indices(self) -> dict[str, int]:
        """States that carry the actuator residual. Noise magnitudes are not in this model."""
        return {"delta": self.base_index["delta"], "duty": self.base_index["duty"]}

    def initial(self, preload: tuple[float, float] = (0.0, 0.0), **state: float) -> State:
        """State vector. Missing chassis states are 0.

        ``preload`` fills both delay lines, so a command that has already been
        held through the delay is what the lags see on the first step. The
        default preload is zero.
        """
        unknown = set(state) - set(self.base_index)
        if unknown:
            raise KeyError(f"unknown state {sorted(unknown)}; names are {tuple(self.base_index)}")
        base = np.zeros(self.n_base)
        for name, value in state.items():
            base[self.base_index[name]] = value
        parts = [base]
        if self.n_steer:
            parts.append(np.full(self.n_steer, preload[0]))
        if self.n_throttle:
            parts.append(np.full(self.n_throttle, preload[1]))
        return State(self.names, np.concatenate(parts))

    def applied_command(self, state: State, command: Iterable[float]) -> np.ndarray:
        """Command that has finished the pure delay and drives the lags on this step."""
        values = self._values(state)
        command = np.asarray(tuple(command), dtype=float).reshape(2)
        steer_hist, throttle_hist = self._histories(values)
        steer = command[0] if self.n_steer == 0 else float(steer_hist[0])
        throttle = command[1] if self.n_throttle == 0 else float(throttle_hist[0])
        return np.array([steer, throttle])

    def step(
        self,
        state: State,
        command: Iterable[float],
        longitudinal_accel: float | None = None,
    ) -> State:
        """Advance one sample: shift the delay lines, then integrate the chassis and the lags."""
        values = self._values(state)
        command = np.asarray(tuple(command), dtype=float).reshape(2)
        applied = self.applied_command(state, command)
        target_delta = _map_steer(float(applied[0]), self.parameters)
        target_duty = _map_throttle(float(applied[1]), self.parameters)
        base = self._integrate(
            values[: self.n_base].copy(), target_delta, target_duty, longitudinal_accel
        )
        return State(self.names, np.concatenate([base, self._shift(values, command)]))

    def continuous_derivative(
        self,
        base_state: np.ndarray,
        target_delta: float,
        target_duty: float,
        longitudinal_accel: float | None = None,
    ) -> np.ndarray:
        """Derivative of the chassis and actuator state at a held lag target."""
        return self._derivative(
            np.asarray(base_state, dtype=float), target_delta, target_duty, longitudinal_accel
        )

    def jacobian_step(
        self,
        state: State,
        command: Iterable[float],
        longitudinal_accel: float | None = None,
        eps: float = 1e-6,
    ) -> np.ndarray:
        """Dense ``dx_{k+1}/dx_k`` of ``step`` by central differences."""
        values = self._values(state)
        command = np.asarray(tuple(command), dtype=float)

        def call(point: np.ndarray) -> np.ndarray:
            return self.step(State(self.names, point), command, longitudinal_accel).values

        return numerical_jacobian(call, values, eps)

    def jacobian_command(
        self,
        state: State,
        command: Iterable[float],
        longitudinal_accel: float | None = None,
        eps: float = 1e-6,
    ) -> np.ndarray:
        """Dense ``dx_{k+1}/du_k``. A command still inside the delay has a zero column."""
        self._values(state)
        command = np.asarray(tuple(command), dtype=float)

        def call(control: np.ndarray) -> np.ndarray:
            return self.step(state, control, longitudinal_accel).values

        return numerical_jacobian(call, command, eps)

    def _values(self, state: State) -> np.ndarray:
        if not isinstance(state, State):
            raise TypeError("state must be a State from this model")
        if state.names != self.names:
            raise ValueError("state names do not match this model")
        return state.values

    def _derivative(
        self,
        base: np.ndarray,
        target_delta: float,
        target_duty: float,
        longitudinal_accel: float | None,
    ) -> np.ndarray:
        if self.chassis == DYNAMIC:
            out = dynamic_derivative(base, self.parameters)
        else:
            accel = longitudinal_accel
            if accel is None:
                speed = float(base[self.base_index["v"]])
                duty = float(base[self.base_index["duty"]])
                accel = longitudinal_force(speed, duty, self.parameters) / self.parameters.mass
            out = kinematic_derivative(base, accel, self.parameters)
        delta = base[self.base_index["delta"]]
        duty = base[self.base_index["duty"]]
        out[self.base_index["delta"]] = (target_delta - delta) / self.parameters.steer_time_constant
        duty_rate = (target_duty - duty) / self.parameters.throttle_time_constant
        out[self.base_index["duty"]] = _clip_rate(duty_rate, self.parameters.throttle_slew)
        return out

    def _integrate(
        self,
        base: np.ndarray,
        target_delta: float,
        target_duty: float,
        longitudinal_accel: float | None,
    ) -> np.ndarray:
        def deriv(x: np.ndarray) -> np.ndarray:
            return self._derivative(x, target_delta, target_duty, longitudinal_accel)

        if self.method == EULER:
            return base + self.dt * deriv(base)
        midpoint = base + 0.5 * self.dt * deriv(base)
        return base + self.dt * deriv(midpoint)

    def _histories(self, state: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        cursor = self.n_base
        steer = state[cursor : cursor + self.n_steer]
        cursor += self.n_steer
        throttle = state[cursor : cursor + self.n_throttle]
        return steer, throttle

    def _shift(self, state: np.ndarray, command: np.ndarray) -> np.ndarray:
        parts = []
        steer, throttle = self._histories(state)
        if self.n_steer:
            updated = np.roll(steer, -1)
            updated[-1] = command[0]
            parts.append(updated)
        if self.n_throttle:
            updated = np.roll(throttle, -1)
            updated[-1] = command[1]
            parts.append(updated)
        if not parts:
            return np.zeros(0)
        return np.concatenate(parts)


def _state_index(layout: Sequence[tuple[str, str, str]]) -> dict[str, int]:
    return {name: i for i, (name, _unit, _meaning) in enumerate(layout)}


def _clip_rate(rate: float, limit: float) -> float:
    if math.isinf(limit):
        return rate
    if rate > limit:
        return limit
    if rate < -limit:
        return -limit
    return rate


def _map_steer(command: float, parameters: Parameters) -> float:
    return parameters.steer_gain * command + parameters.steer_offset


def _map_throttle(command: float, parameters: Parameters) -> float:
    if abs(command) < parameters.throttle_deadzone:
        command = 0.0
    return parameters.throttle_gain * command + parameters.throttle_offset


CAR_DEFAULT_BASE = "car_kinematic_rk2_v1"

_CAR_PARAM_FIELDS: tuple[tuple[str, str], ...] = (
    ("mass", "mass_kg"),
    ("yaw_inertia", "yaw_inertia_kg_m2"),
    ("lf", "lf_m"),
    ("lr", "lr_m"),
    ("cornering_front", "cornering_front_n_per_rad"),
    ("cornering_rear", "cornering_rear_n_per_rad"),
    ("motor_gain", "motor_gain_n"),
    ("motor_speed_gain", "motor_speed_gain_n_s_per_m"),
    ("rolling_resistance", "rolling_resistance_n"),
    ("drag", "drag_n_s2_per_m2"),
    ("steer_gain", "steer_gain_rad"),
    ("steer_offset", "steer_offset_rad"),
    ("steer_time_constant", "steer_time_constant_s"),
    ("steer_delay", "steer_delay_s"),
    ("throttle_gain", "throttle_gain"),
    ("throttle_offset", "throttle_offset"),
    ("throttle_deadzone", "throttle_deadzone"),
    ("throttle_slew", "throttle_slew_per_s"),
    ("throttle_time_constant", "throttle_time_constant_s"),
    ("throttle_delay", "throttle_delay_s"),
)


def car_descriptor(
    params: Parameters,
    *,
    dt_s: float = 0.0333333333,
    base: str = CAR_DEFAULT_BASE,
    noise: dict | None = None,
    weights: dict | None = None,
) -> dict:
    """Build the ``car`` descriptor from ``Parameters`` (standard JSON, no silent fallback)."""
    body: dict = {}
    for attr, key in _CAR_PARAM_FIELDS:
        val = float(getattr(params, attr))
        if attr == "throttle_slew" and math.isinf(val):
            body[key] = None
        else:
            body[key] = val
    body["process_dt_s"] = float(dt_s)
    body["tire"] = str(params.tire)
    if params.pacejka_front is not None:
        body["pacejka_front"] = [float(v) for v in params.pacejka_front]
    if params.pacejka_rear is not None:
        body["pacejka_rear"] = [float(v) for v in params.pacejka_rear]
    body["status"] = str(params.status)
    body["source"] = str(params.source)
    desc: dict = {
        "name": "car",
        "base": base,
        "params": body,
    }
    if noise:
        desc["noise"] = dict(noise)
    if weights is not None:
        desc["weights"] = dict(weights)
    return desc


def car_from_descriptor(desc: dict) -> tuple[Parameters, float]:
    """Validate and convert a ``car`` descriptor to ``(Parameters, dt_s)``."""
    p = desc["params"]
    kwargs: dict = {}
    for attr, key in _CAR_PARAM_FIELDS:
        raw = p[key]
        if attr == "throttle_slew" and raw is None:
            kwargs[attr] = math.inf
        else:
            kwargs[attr] = float(raw)
    kwargs["tire"] = str(p["tire"])
    if p.get("pacejka_front") is not None:
        kwargs["pacejka_front"] = tuple(float(v) for v in p["pacejka_front"])
    if p.get("pacejka_rear") is not None:
        kwargs["pacejka_rear"] = tuple(float(v) for v in p["pacejka_rear"])
    kwargs["status"] = str(p["status"])
    kwargs["source"] = str(p["source"])
    return Parameters(**kwargs), float(p["process_dt_s"])


def save_car(
    params: Parameters,
    path: object,
    *,
    dt_s: float = 0.0333333333,
    base: str = CAR_DEFAULT_BASE,
    noise: dict | None = None,
    weights: dict | None = None,
) -> dict:
    """Write ``models/car.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = car_descriptor(params, dt_s=dt_s, base=base, noise=noise, weights=weights)
    write_descriptor(desc, Path(path))
    return desc


def load_car(path: object) -> tuple[Parameters, float, dict]:
    """Read and validate ``(Parameters, dt_s, descriptor)`` from ``models/car.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    params, dt_s = car_from_descriptor(desc)
    return params, dt_s, desc
