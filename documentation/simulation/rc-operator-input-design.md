# Operator RC Input

Browser-based keyboard and gamepad control for both vehicles, hosted on the companion (`ros/src/evader_operator/`, HTTP/WebSocket on port `8090`).

```mermaid
flowchart LR
  IN["Gamepad / Keyboard (browser :8090)"] -->|WebSocket 50 Hz| OB[operator_bridge]
  OB -->|MAVROS rc/override| Q[Quad: /uav/mavros]
  OB -->|CarRcRadio: UDP 5511 sim / radio field| C[Car: ArduRover]
  OB -->|UDP 8091 pause/play on loss| GZ[gz_controls]
```

## Design

- **Control page:** Static HTML/JS served by `operator_bridge`. Reads browser Gamepad API and keyboard at 50 Hz, sends raw axes `[-1, 1]` and buttons over WebSocket. One tab per vehicle. Also displays live MJPEG camera/FPV feeds and FollowCar / Cancel-and-land buttons (`/uav/mission`).
- **Channel maps (`ros/src/evader_operator/evader_operator/maps/`):** One TOML file per vehicle (`car.toml`, `quad.toml`) defining stick axes, inversions, keyboard ramp/hold behavior, and 6-slot mode switch PWM (`1165`–`1815` µs). Defaults follow ArduPilot (roll/steer ch 1, throttle ch 3, mode ch 5 Copter / ch 8 Rover).
- **Vehicle paths:**
  - **Quad:** MAVROS `rc/override` on `/uav/mavros`. Taking sticks moves an armed Guided quad to Loiter.
  - **Car:** `CarRcRadio` abstraction — sends 16-channel little-endian `uint16` PWM packets to SITL UDP `5511` in sim, or a field radio device (stubbed). Forced disarm via `/uav/rover_arm_command` idles outbound car RC.
- **Controller loss is a sim error:** If the WebSocket closes, gamepad disconnects, or input times out, the bridge stops sending packets, reports an error in the UI/log, and pauses Gazebo via `gz_controls` (UDP `8091`) until reconnected.

## Open Items

- Field transmitter protocol/channel layout is unmeasured (TOML maps use ArduPilot defaults).
- Field `CarRcRadio` device backend is unimplemented.
- Real Xbox controller via browser Gamepad API and background-tab throttling are unverified.

## Notebooks

- **Analysis demo** (`analysis/notebooks/rc_mapping.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (raw `/ugv/mavros/rc/in` to normalized `(steer, throttle)` replay with speed/reverse transitions, `sat_frac` / `dz_frac` / `rate_hz` and deadzone clipping checks, and group-level anomaly placement).
- **Sizing & tuning** (`analysis/tuning/`): RC trim, deadzone, and endpoint calibration studies.
