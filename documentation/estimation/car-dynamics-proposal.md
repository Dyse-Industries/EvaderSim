# Car Dynamics Model

Planar car process model stepped by `ugv_estimator` (`evader_py.estimation.car_dynamics`) between camera frames. Mass, inertia, tire parameters, delays, and actuator responses are unmeasured; sim values are placeholders. The beacon and camera sensors that observe this state are defined in [`../sensors/ir-camera-beacon-model.md`](../sensors/ir-camera-beacon-model.md) and [`../sensors/quad-pose-sensors.md`](../sensors/quad-pose-sensors.md).

## Actuator & Chassis Equations

1. **Actuator delay + first-order lag** (steering \(\delta_a\) and throttle \(d_a\), applied to manual RC input `(steer, throttle)`):

$$\dot{\delta}_a = \frac{1}{T_c}\bigl(d(t - \tau) - \delta_a\bigr)$$

Discrete pure delay \(\tau\) is a shift register of integer sample periods; throttle additionally obeys `MOT_SLEWRATE`, `ATC_ACCEL_MAX` / `ATC_DECEL_MAX`, and ESC dead zone [3], [6], [7].

2. **Single-track dynamic chassis** (state \([X, Y, \varphi, v_x, v_y, \omega]\), rear-wheel drive, pitch/roll/load-transfer omitted [8]):

$$\begin{aligned}
\dot{X} &= v_x\cos\varphi - v_y\sin\varphi, \qquad \dot{Y} = v_x\sin\varphi + v_y\cos\varphi, \qquad \dot{\varphi} = \omega \\
\dot{v}_x &= \frac{1}{m}\left(F_{r,x} - F_{f,y}\sin\delta_a + m v_y\omega\right), \qquad F_{r,x} = (C_{m1} - C_{m2} v_x)\,d_a - C_r - C_d v_x^2 \\
\dot{v}_y &= \frac{1}{m}\left(F_{r,y} + F_{f,y}\cos\delta_a - m v_x\omega\right), \qquad \dot{\omega} = \frac{1}{I_z}\left(F_{f,y} l_f\cos\delta_a - F_{r,y} l_r\right)
\end{aligned}$$

3. **Kinematic bicycle chassis** (used at zero/low speed where slip angles are singular [9]): driven by \(\delta_a\) and longitudinal acceleration (computed from \(F_{r,x}/m\) when not overridden), parameterized by axle distances \(l_f, l_r\).

## Step Pseudocode

```text
step(state, (steer_cmd, throttle_cmd), dt):
  steer_delayed, throttle_delayed = shift_register.push(steer_cmd, throttle_cmd)
  delta_a, d_a = first_order_lag(state.actuators, steer_delayed, throttle_delayed, dt)

  if chassis == KINEMATIC:
    a_x = longitudinal_accel if provided else F_rx(d_a, state.v) / m
    return rk2_kinematic(state, delta_a, a_x, l_f, l_r, dt)
  else:  # DYNAMIC (singular at v_x == 0)
    return rk2_dynamic(state, delta_a, d_a, params, dt)
```

- Adds no process noise; `ekf.predict` adds `PROCESS_NOISE_STD` separately.
- Offline field identification fits delay, repeatable transient (time constant, gain, slew, dead zone), and residual per mode (Manual vs. Guided) without folding controller dynamics into the chassis.

## Pipeline Contract (`car`, `rc_mapping`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Declare** | Chassis spec (`l_f`, `l_r`, `m`, `I_z`, drivetrain), ArduRover `.parm` (`MOT_SLEWRATE`, `ATC_*`, `RC1_*`, `RC3_*`, `RCMAP_*`) | `models/car.json` (`l_f`, `l_r`, `m`, `I_z`, `mot_slewrate`, `atc_accel_max`, `atc_decel_max`), `models/rc_mapping.json` (`steer_channel`, `throttle_channel`, `steer_rc`, `throttle_rc`, `steering_reversed_when_reversing`) |
| **Pre: Fit** | Bench / prior field step, chirp, coast-down, and slalom logs (sim-run fits run in **Post**), declared `models/car.json` | `models/car.json` (`tau_steer`, `tau_throttle`, `delay_steps`, `steer_gain`, `throttle_gain`, `esc_deadzone`, `C_m1`, `C_m2`, `C_r`, `C_d`, `C_af`, `C_ar`, `switch_speed_mps`) |
| **Live** | `config/<sim\|field>.yaml` (`process_dt_s`, `integrator`), `models/{car,rc_mapping}.json` | Predicted car state in `ugv_estimator` |
| **Post: P1 Analyze** | Recorded MCAP bag (`/ugv/mavros/rc/in`), `truth.jsonl`, `models/{car,rc_mapping}.json` | `stats/models/car.json` (open-loop `pos_rmse_m`, `heading_rmse_rad`, `final_drift_m`, 1-step residual `dx`/`dy`/`dphi`), `stats/models/rc_mapping.json` (`sat_frac`, `dz_frac`, `rate_hz`) |
| **Post: P4 Score** | P3 MC runs, `truth.jsonl` | `verdicts/car.json` (ranked by open-loop horizon `pos_rmse_m` & `heading_rmse_rad`) |

## Open

- Tire model (linear cornering stiffness vs. Pacejka) and kinematic-to-dynamic switch speed.
- Whether the field car is rear-wheel drive and measured values for all chassis/actuator parameters.

## References

[3] ArduPilot Dev Team, "Tuning Speed and Throttle," *Rover documentation*.
[6] W. Kennedy, "Adaptive Steering Actuator Delay Compensation for a Vehicle Lateral Control System," Auburn Univ., 2023.
[7] D. Kalaria, Q. Lin, and J. M. Dolan, "Delay-aware Robust Control for Safe Autonomous Driving," *IV*, 2022.
[8] A. Liniger, A. Domahidi, and M. Morari, "Optimization-based autonomous racing of 1:43 scale RC cars," *Optim. Control Appl. Methods*, vol. 36, no. 5, pp. 628–647, 2015.
[9] J. Kong et al., "Kinematic and dynamic vehicle models for autonomous driving control design," *IV*, 2015, pp. 1094–1099.

## Notebooks

- **Analysis demo** (`analysis/notebooks/car.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (open-loop `rk2_kinematic` / `rk2_dynamic` rollout fan over `truth.jsonl`, `pos_rmse_m` / `heading_rmse_rad` / `final_drift_m` and 1-step residuals vs. speed and throttle sign, and P3 MC rollout fan ranked in `verdicts/car.json`).
- **Sizing & tuning** (`analysis/tuning/`): Manual implementation of car dynamics fitting before automation (`l_f`, `l_r`, `m`, `I_z`, `mot_slewrate`, `atc_accel_max`, `atc_decel_max`, and `rc_mapping.json` remain `Pre: Declare` inputs from chassis specs and ArduRover `.parm`):
  - `tau_steer`, `tau_throttle`, `delay_steps`, `steer_gain`, `throttle_gain`, `esc_deadzone` (**Bench + Bag** step/chirp RC logs, fit separately for `Manual` vs. `Guided`).
  - `C_m1`, `C_m2`, `C_r`, `C_d` (**Bag** multi-window open-loop rollout fits over straight-line accel and coast-down logs, validated across 2–3+ diverse bags).
  - `C_af`, `C_ar`, `switch_speed_mps` (**Bag** speed-swept slalom and steady-state circle logs in `Manual` mode, checking low-speed slip-angle singularity).
  - Coast braking `v_0` and decoupled `v_0,cov` (**Model + Bag** zero-throttle coast segments).
