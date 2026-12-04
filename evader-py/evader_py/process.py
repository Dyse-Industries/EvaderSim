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

No parameter has a default value. ``example_parameters`` in
``evader_py.scenes`` is the one coefficient set: sim-model values replace
the round numbers wherever the sim model has them. On the kinematic chassis,
an omitted longitudinal acceleration is the dynamic force law divided by mass.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from evader_py.geometry import numerical_jacobian
from evader_py.record import Record, format_records

DYNAMIC = "dynamic"
KINEMATIC = "kinematic"
EULER = "euler"
RK2 = "rk2"
LINEAR = "linear"
PACEJKA = "pacejka"

# Both chassis layouts start with the pose so a measurement can read it
# without knowing which chassis is in use.
DYNAMIC_STATES: Tuple[Tuple[str, str, str], ...] = (
    ("X", "m", "CG position along map X"),
    ("Y", "m", "CG position along map Y"),
    ("phi", "rad", "heading of body x, from map X toward map Y"),
    ("vx", "m/s", "CG velocity along body x"),
    ("vy", "m/s", "CG velocity along body y"),
    ("omega", "rad/s", "yaw rate"),
    ("delta", "rad", "achieved front-wheel angle"),
    ("duty", "1", "achieved motor command"),
)
KINEMATIC_STATES: Tuple[Tuple[str, str, str], ...] = (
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

    names: Tuple[str, ...]
    values: np.ndarray

    def __post_init__(self) -> None:
        values = np.asarray(self.values, dtype=float).reshape(-1).copy()
        if values.size != len(self.names):
            raise ValueError(f"state has {values.size} values and {len(self.names)} names")
        object.__setattr__(self, "names", tuple(self.names))
        object.__setattr__(self, "values", values)

    def __getitem__(self, key):
        return self.values[key]

    def index(self, name: str) -> int:
        try:
            return self.names.index(name)
        except ValueError as exc:
            raise KeyError(name) from exc

    def get(self, name: str) -> float:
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


@dataclass(frozen=True)
class Parameters:
    """Every coefficient the dynamics read.

    ``status`` and ``source`` are the default on every row of ``records``.
    ``provenance`` overrides named rows as ``(name, status, source)``.
    ``example`` is a demonstration number, ``placeholder`` a number copied
    from the sim model, and ``specified`` a number the caller is supplying.
    Nothing here is marked measured.
    """

    mass: float
    yaw_inertia: float
    lf: float
    lr: float
    cornering_front: float
    cornering_rear: float
    motor_gain: float
    motor_speed_gain: float
    rolling_resistance: float
    drag: float
    steer_gain: float
    steer_offset: float
    steer_time_constant: float
    steer_delay: float
    throttle_gain: float
    throttle_offset: float
    throttle_deadzone: float
    throttle_slew: float
    throttle_time_constant: float
    throttle_delay: float
    tire: str
    status: str
    source: str
    pacejka_front: Optional[Tuple[float, float, float]] = None
    pacejka_rear: Optional[Tuple[float, float, float]] = None
    provenance: Tuple[Tuple[str, str, str], ...] = ()

    def __post_init__(self) -> None:
        if self.tire not in (LINEAR, PACEJKA):
            raise ValueError("tire must be 'linear' or 'pacejka'")
        if self.status not in _STATUSES:
            raise ValueError("status must be unmeasured, placeholder, example, or specified")
        marks: List[Tuple[str, str, str]] = []
        seen = set()
        for item in self.provenance:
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
        object.__setattr__(self, "provenance", tuple(marks))
        positive = {
            "mass": self.mass,
            "yaw_inertia": self.yaw_inertia,
            "lf": self.lf,
            "lr": self.lr,
            "steer_time_constant": self.steer_time_constant,
            "throttle_time_constant": self.throttle_time_constant,
        }
        for name, value in positive.items():
            if not np.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive, got {value}")
        for name, value in (
            ("steer_delay", self.steer_delay),
            ("throttle_delay", self.throttle_delay),
            ("throttle_deadzone", self.throttle_deadzone),
        ):
            if not np.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative, got {value}")
        if not (math.isinf(self.throttle_slew) or (np.isfinite(self.throttle_slew) and self.throttle_slew > 0.0)):
            raise ValueError("throttle_slew must be positive or inf (inf means no rate limit)")
        if self.tire == LINEAR:
            for name, value in (("cornering_front", self.cornering_front), ("cornering_rear", self.cornering_rear)):
                if not np.isfinite(value) or value <= 0.0:
                    raise ValueError(f"{name} must be finite and positive for a linear tire")
        else:
            for name, triple in (("pacejka_front", self.pacejka_front), ("pacejka_rear", self.pacejka_rear)):
                if triple is None or len(triple) != 3 or not all(np.isfinite(v) for v in triple):
                    raise ValueError(f"{name} must be a finite (B, C, D) triple for a Pacejka tire")

    def records(self) -> List[Record]:
        slew = self.throttle_slew
        slew_text = "inf" if math.isinf(slew) else f"{slew:g}"
        rows = [
            ("mass", self.mass, "kg", "rigid-body mass m"),
            ("yaw_inertia", self.yaw_inertia, "kg m^2", "yaw inertia Iz"),
            ("lf", self.lf, "m", "CG to front axle"),
            ("lr", self.lr, "m", "CG to rear axle"),
            ("cornering_front", self.cornering_front, "N/rad", "front cornering stiffness C_alpha,f"),
            ("cornering_rear", self.cornering_rear, "N/rad", "rear cornering stiffness C_alpha,r"),
            ("motor_gain", self.motor_gain, "N per duty", "motor force slope Cm1"),
            ("motor_speed_gain", self.motor_speed_gain, "N s/m per duty", "motor force speed slope Cm2"),
            ("rolling_resistance", self.rolling_resistance, "N", "rolling resistance Cr"),
            ("drag", self.drag, "N s^2/m^2", "quadratic drag Cd"),
            ("steer_gain", self.steer_gain, "rad per command", "command to wheel angle"),
            ("steer_offset", self.steer_offset, "rad", "wheel-angle bias"),
            ("steer_time_constant", self.steer_time_constant, "s", "steering lag Tc"),
            ("steer_delay", self.steer_delay, "s", "steering pure delay tau"),
            ("throttle_gain", self.throttle_gain, "duty per command", "command to motor duty"),
            ("throttle_offset", self.throttle_offset, "duty", "motor-command bias"),
            ("throttle_deadzone", self.throttle_deadzone, "command", "commands inside this band map to zero"),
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
        rows = self.records()
        sources: List[str] = []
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


def delay_steps(delay_s: float, dt: float) -> Tuple[int, float]:
    """Whole sample periods that hold ``delay_s``, and the leftover seconds.

    The leftover is ``n * dt - delay_s``. A nonzero leftover means the sample
    time does not divide the delay.
    """
    if delay_s < 0.0 or dt <= 0.0:
        raise ValueError("delay must be non-negative and dt positive")
    steps = int(round(delay_s / dt))
    return steps, steps * dt - delay_s


def longitudinal_force(vx: float, duty: float, parameters: Parameters) -> float:
    """Rear longitudinal force from the motor command.

    The quadratic drag term is the published forward-speed expression. It
    does not change sign when ``vx`` changes sign.
    """
    return (
        (parameters.motor_gain - parameters.motor_speed_gain * vx) * duty
        - parameters.rolling_resistance
        - parameters.drag * vx * vx
    )


def slip_angles(vx: float, vy: float, omega: float, delta: float, parameters: Parameters) -> Tuple[float, float]:
    """Front and rear slip angles. Undefined at zero longitudinal speed."""
    if vx == 0.0 or not np.isfinite(vx):
        raise ValueError("dynamic tire model is singular at zero longitudinal speed")
    alpha_f = -math.atan2(omega * parameters.lf + vy, vx) + delta
    alpha_r = math.atan2(omega * parameters.lr - vy, vx)
    return alpha_f, alpha_r


def lateral_forces(alpha_f: float, alpha_r: float, parameters: Parameters) -> Tuple[float, float]:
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
    out[index["vx"]] = (force_x - force_f * math.sin(delta) + parameters.mass * vy * omega) / parameters.mass
    out[index["vy"]] = (force_r + force_f * math.cos(delta) - parameters.mass * vx * omega) / parameters.mass
    out[index["omega"]] = (force_f * parameters.lf * math.cos(delta) - force_r * parameters.lr) / parameters.yaw_inertia
    return out


def kinematic_derivative(state: np.ndarray, longitudinal_accel: float, parameters: Parameters) -> np.ndarray:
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

    def __init__(self, parameters: Parameters, dt: float, chassis: str, method: str):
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
        self.n_throttle, self.throttle_delay_remainder_s = delay_steps(parameters.throttle_delay, dt)

    @property
    def names(self) -> Tuple[str, ...]:
        names = [name for name, _unit, _meaning in self.base_states]
        names.extend(f"steer_delay_{i}" for i in range(self.n_steer))
        names.extend(f"throttle_delay_{i}" for i in range(self.n_throttle))
        return tuple(names)

    @property
    def n(self) -> int:
        return len(self.names)

    @property
    def actuator_indices(self) -> Dict[str, int]:
        """States that carry the actuator residual. Noise magnitudes are not in this model."""
        return {"delta": self.base_index["delta"], "duty": self.base_index["duty"]}

    def initial(self, preload: Tuple[float, float] = (0.0, 0.0), **state: float) -> State:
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
        longitudinal_accel: Optional[float] = None,
    ) -> State:
        values = self._values(state)
        command = np.asarray(tuple(command), dtype=float).reshape(2)
        applied = self.applied_command(state, command)
        target_delta = _map_steer(float(applied[0]), self.parameters)
        target_duty = _map_throttle(float(applied[1]), self.parameters)
        base = self._integrate(values[: self.n_base].copy(), target_delta, target_duty, longitudinal_accel)
        return State(self.names, np.concatenate([base, self._shift(values, command)]))

    def continuous_derivative(
        self,
        base_state: np.ndarray,
        target_delta: float,
        target_duty: float,
        longitudinal_accel: Optional[float] = None,
    ) -> np.ndarray:
        """Derivative of the chassis and actuator state at a held lag target."""
        return self._derivative(np.asarray(base_state, dtype=float), target_delta, target_duty, longitudinal_accel)

    def jacobian_step(
        self,
        state: State,
        command: Iterable[float],
        longitudinal_accel: Optional[float] = None,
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
        longitudinal_accel: Optional[float] = None,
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
        longitudinal_accel: Optional[float],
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
        longitudinal_accel: Optional[float],
    ) -> np.ndarray:
        def deriv(x: np.ndarray) -> np.ndarray:
            return self._derivative(x, target_delta, target_duty, longitudinal_accel)

        if self.method == EULER:
            return base + self.dt * deriv(base)
        midpoint = base + 0.5 * self.dt * deriv(base)
        return base + self.dt * deriv(midpoint)

    def _histories(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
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


def _state_index(layout: Sequence[Tuple[str, str, str]]) -> Dict[str, int]:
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


def self_check() -> None:
    """Interface checks. They exercise the algebra. They are not a vehicle trial."""
    from evader_py.scenes import example_parameters, sim_body_mass_placeholder

    parameters = example_parameters()
    if parameters.status != "example":
        raise AssertionError("the default coefficient status is not example")
    if not parameters.provenance:
        raise AssertionError("the sim-model coefficients were not applied")
    rows = {row.name: row for row in parameters.records()}
    mass, mass_source = sim_body_mass_placeholder()
    if parameters.mass != mass or rows["mass"].status != "placeholder" or rows["mass"].source != mass_source:
        raise AssertionError("sim mass is not the SDF body-link placeholder")
    if parameters.yaw_inertia != 0.1 or rows["yaw_inertia"].status != "placeholder":
        raise AssertionError("sim yaw inertia is not the SDF body-link izz")
    if (parameters.lf, parameters.lr) != (0.16, 0.16) or rows["lf"].status != "placeholder" or rows["lr"].status != "placeholder":
        raise AssertionError("sim axle distances are not the SDF wheel poses")
    if rows["lf"].source != rows["lr"].source:
        raise AssertionError("the two axle distances do not share a source")
    placeholders = {name for name, row in rows.items() if row.status == "placeholder"}
    if placeholders != {"mass", "yaw_inertia", "lf", "lr"}:
        raise AssertionError(f"unexpected placeholder rows {sorted(placeholders)}")
    for name in ("cornering_front", "motor_gain", "steer_gain", "throttle_gain", "steer_delay"):
        if rows[name].status != "example" or rows[name].source != parameters.source:
            raise AssertionError(f"{name} is not an interface round number")
    if any(row.status not in ("placeholder", "example") for row in rows.values()):
        raise AssertionError("sim parameters use a status other than placeholder or example")
    dt = 0.05
    dynamic = Model(parameters, dt, DYNAMIC, EULER)
    state = dynamic.initial(vx=2.0)
    nxt = dynamic.step(state, (0.0, 0.0))
    if abs(nxt[dynamic.base_index["X"]] - 2.0 * dt) > 1e-12:
        raise AssertionError("straight coast did not advance X by vx*dt")
    if abs(nxt[dynamic.base_index["Y"]]) > 1e-12:
        raise AssertionError("straight coast moved Y")
    if abs(nxt[dynamic.base_index["delta"]] - 0.05 * (0.0 - 0.0) / 0.2) > 1e-12:
        raise AssertionError("zero steer command moved the wheel")

    steered = dynamic.initial(vx=2.0)
    one = dynamic.step(steered, (0.2, 0.0))
    if abs(one[dynamic.base_index["delta"]]) > 1e-12:
        raise AssertionError("the first delayed steer command was applied early")
    two = dynamic.step(one, (0.2, 0.0))
    if abs(two[dynamic.base_index["delta"]]) > 1e-12:
        raise AssertionError("the second delayed steer command was applied early")
    three = dynamic.step(two, (0.2, 0.0))
    if abs(three[dynamic.base_index["delta"]] - 0.05) > 1e-12:
        raise AssertionError("the steer command did not leave the delay line")

    powered = dynamic.initial(vx=2.0, preload=(0.0, 1.0))
    powered = dynamic.step(powered, (0.0, 1.0))
    if powered[dynamic.base_index["duty"]] <= 0.0:
        raise AssertionError("a preloaded throttle did not raise duty")
    powered = dynamic.step(powered, (0.0, 1.0))
    if powered[dynamic.base_index["vx"]] <= 2.0:
        raise AssertionError("throttle did not raise vx")

    stopped = dynamic.initial(vx=0.0, vy=0.1)
    try:
        dynamic.step(stopped, (0.0, 0.0))
    except ValueError as exc:
        if "singular" not in str(exc):
            raise
    else:
        raise AssertionError("zero longitudinal speed must not run the dynamic tire model")

    kinematic = Model(parameters, dt, KINEMATIC, RK2)
    coast = kinematic.initial(v=2.0, phi=0.0)
    moved = kinematic.step(coast, (0.0, 0.0), longitudinal_accel=0.0)
    if abs(moved[kinematic.base_index["X"]] - 2.0 * dt) > 1e-12:
        raise AssertionError("kinematic coast did not advance X by v*dt")
    if abs(moved[kinematic.base_index["phi"]]) > 1e-12:
        raise AssertionError("kinematic coast changed heading")

    turning = kinematic.initial(v=2.0, delta=0.1, preload=(0.1, 0.0))
    turning = kinematic.step(turning, (0.1, 0.0), longitudinal_accel=0.0)
    if turning[kinematic.base_index["phi"]] <= 0.0:
        raise AssertionError("a held steer angle did not change heading")

    parked = kinematic.step(kinematic.initial(), (0.0, 0.0))
    if abs(parked.get("v")) > 1e-12 or abs(parked.get("X")) > 1e-12:
        raise AssertionError("a parked kinematic step gained speed")
    rest_jac = kinematic.jacobian_step(kinematic.initial(), (0.0, 0.0))
    if rest_jac.shape != (kinematic.n, kinematic.n) or not np.isfinite(rest_jac).all():
        raise AssertionError("kinematic Jacobian at rest is not finite")
    powered_rest = kinematic.initial(duty=1.0, preload=(0.0, 1.0))
    forced = kinematic.step(powered_rest, (0.0, 1.0))
    if abs(forced.get("v") - dt * parameters.motor_gain / parameters.mass) > 1e-12:
        raise AssertionError("omitted accel did not follow force over mass")
    overridden = kinematic.step(powered_rest, (0.0, 1.0), longitudinal_accel=0.0)
    if abs(overridden.get("v")) > 1e-12:
        raise AssertionError("a passed accel did not override the force law")

    coasting = dynamic.initial(vx=2.0)
    jac = dynamic.jacobian_step(coasting, (0.0, 0.0))
    if jac.shape != (dynamic.n, dynamic.n):
        raise AssertionError("jacobian_step shape")
    if abs(jac[dynamic.base_index["X"], dynamic.base_index["X"]] - 1.0) > 1e-9:
        raise AssertionError("coast Jacobian does not hold X")
    if abs(jac[dynamic.base_index["X"], dynamic.base_index["vx"]] - dt) > 1e-9:
        raise AssertionError("coast Jacobian does not carry vx*dt into X")
    if abs(jac[dynamic.names.index("steer_delay_0"), dynamic.names.index("steer_delay_1")] - 1.0) > 1e-9:
        raise AssertionError("the steer delay line is not a shift register")

    if slew_from_mot_slewrate(0.0, 1.0) != math.inf:
        raise AssertionError("MOT_SLEWRATE 0 did not disable the limit")
    if abs(slew_from_mot_slewrate(100.0, 1.0) - 1.0) > 1e-12:
        raise AssertionError("MOT_SLEWRATE 100 did not span full scale in one second")
    steps, remainder = delay_steps(0.1, 0.05)
    if steps != 2 or abs(remainder) > 1e-12:
        raise AssertionError("delay_steps")
    command_jac = dynamic.jacobian_command(dynamic.initial(vx=2.0), (0.2, 0.0))
    if abs(command_jac[dynamic.base_index["delta"], 0]) > 1e-9:
        raise AssertionError("a command still inside the delay moved delta")
    if abs(command_jac[dynamic.names.index("steer_delay_1"), 0] - 1.0) > 1e-9:
        raise AssertionError("the new command did not land in the newest delay slot")

    if abs(lag_held(0.0, 1.0, 0.2, 0.2) - (1.0 - math.exp(-1.0))) > 1e-12:
        raise AssertionError("lag_held")
    prompt = replace(parameters, steer_delay=0.0, throttle_delay=0.0)
    fine = Model(prompt, 0.001, DYNAMIC, EULER)
    held = fine.initial(vx=2.0)
    for _ in range(200):
        held = fine.step(held, (1.0, 0.0))
    if abs(held[fine.base_index["delta"]] - (1.0 - math.exp(-1.0))) > 2e-3:
        raise AssertionError("a fine Euler lag did not approach the exact sample")

    spinning = dynamic.initial(vx=2.0, phi=3.0, omega=1.0)
    spun = dynamic.step(spinning, (0.0, 0.0))
    if abs(spun[dynamic.base_index["phi"]] - 3.05) > 1e-12:
        raise AssertionError("heading was wrapped inside step")
    if abs(wrap_angle(spun[dynamic.base_index["phi"]]) - wrap_angle(3.05)) > 1e-12:
        raise AssertionError("wrap_angle")

    pacejka = replace(
        parameters,
        tire="pacejka",
        pacejka_front=(1.0, 1.0, 1.0),
        pacejka_rear=(1.0, 1.0, 1.0),
    )
    pacejka_model = Model(pacejka, dt, DYNAMIC, EULER)
    pacejka_model.step(pacejka_model.initial(vx=2.0), (0.0, 0.0))

    try:
        replace(parameters, mass=0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("a non-positive mass must be rejected")
    try:
        Parameters()  # type: ignore[call-arg]
    except TypeError:
        pass
    else:
        raise AssertionError("a parameter set with missing fields must be rejected")
