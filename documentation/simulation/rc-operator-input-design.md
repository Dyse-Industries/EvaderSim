# Operator RC Input (rc-operator-input)

![Date Badge](https://img.shields.io/badge/Date-December_1,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

---

### 1. Introduction

Trainees should be able to drive the car or command the quad in the simulator with a keyboard or an Xbox controller, and the vehicle software should behave as it does in the field. In the field each vehicle has a manual RC receiver with override priority: the quad flies in Loiter or Stabilize and the car drives in MANUAL. The simulator should therefore deliver stick input through the same receiver path, not through MAVLink overrides, so that modes, arming, failsafes and RC calibration all behave as they do on the real flight controllers.

This design covers only the operator input path, from the trainee's controller to each SITL vehicle. Views, GCS hookup, scenarios and session recording are separate pieces of the training sim.

Scenarios:

- **Drive the car**: a trainee drives the rover in MANUAL with an Xbox controller, switches to HOLD and back, and the car reacts within one control frame. Failure: lag, wrong channel, or a mode switch that does nothing.
- **Fly the quad**: a trainee arms the copter with the stick gesture, takes off and flies in Loiter or Stabilize. Failure: cannot arm, or sticks map to the wrong axes.
- **Two seats**: one trainee drives the car while another flies the quad, at the same time.
- **Controller lost**: the trainee's controller or browser tab disconnects. This is a simulator error, not a training event: the trainee and the operator are told at once, and the whole sim pauses until the controller is back.

---

### 2. Requirements

1. **Controllers.** Each vehicle can be controlled with an Xbox controller or the keyboard on the Mac, with nothing to install on the Mac beyond a web browser.
2. **Receiver path.** Input reaches ArduPilot as RC receiver input, below MAVLink override in priority, as a field receiver does.
3. **Field layout.** Channel order, stick mode and mode-switch slots come from one per-vehicle map file, so they can match the field transmitters once those are known. Until then the map uses ArduPilot defaults.
4. **Both vehicles.** The car and the quad can be controlled at the same time from separate controllers or browser tabs.
5. **Live session.** Input runs for as long as the sim runs, at the receiver rate, in real time.
6. **Controller loss is an error.** A disconnected controller or tab is reported as a simulator error, in the page and in the bridge log, and is never presented as an RC-loss scenario. While the error is up the sim is paused. RC-loss drills, if wanted, are separate scenarios.
7. **Docker only.** Everything except the browser runs in the Compose stack.

---

### 3. Technical Overview

The trainee opens a control page in the browser, which also shows the drone's camera stream. The page reads the controller with the browser Gamepad API and the keyboard with key events, and streams normalized stick and switch values over a WebSocket. A small bridge service in the Compose stack receives them, applies the vehicle's channel map, and sends 16-channel PWM packets to that vehicle's SITL RC port (5501 for the quad, instance 0; 5511 for the car, instance 1) [1], [2].

The bridge shares the SITL network namespace like the other services, so only the page's HTTP/WebSocket port is published to the host [8]. No USB device and no MAVLink connection are involved.

```mermaid
flowchart LR
    subgraph Mac
      PAD[Xbox controller] --> PAGE[Control page in browser]
      KEY[Keyboard] --> PAGE
    end
    PAGE -->|WebSocket, published port| BR[rc-bridge service]
    subgraph Compose stack
      BR -->|UDP 5501, 16 x uint16 PWM| Q[Quad: ArduCopter SITL, instance 0]
      BR -->|UDP 5511, 16 x uint16 PWM| C[Car: ArduRover SITL, instance 1]
      Q --> GZ[Gazebo]
      C --> GZ
    end
```

---

### 4. Architecture

The program lives in `ros/src/evader_operator/` on the companion. Quad sticks use MAVROS `rc/override`. Car sticks use the quad-mounted RC radio, remapped in sim to SITL UDP 5511.

#### 4.1 Control page

- Static HTML and JavaScript served by the bridge.
- A vehicle selector (car or quad) per tab, so two trainees use two tabs, or two controllers on one Mac use two tabs each bound to a gamepad index.
- Reads the gamepad's sticks, triggers and buttons, or the set of keys held down, at 50 Hz and sends them as they are (axes -1 to 1, buttons true/false). The bridge does all mapping and keyboard ramping, so there is one implementation of it.
- Shows the live channel values and the selected mode so the trainee can see what the vehicle receives.

#### 4.2 Channel map

One TOML file per vehicle, `sim/evader_operator/maps/car.toml` and `quad.toml` (TOML because Python reads it with the standard library). In outline:

```toml
# Quad (ArduCopter SITL, instance 0). Mode 2 sticks and ArduPilot's default
# channel layout until the field transmitter's layout is known.
# Arm with throttle low and yaw right, as on a field transmitter.
vehicle = "quad"
sitl_rc_port = 5501          # 5501 + 10 x instance

[channels]
1 = { axis = "right_x" }                    # roll
2 = { axis = "right_y" }                    # pitch (stick forward = pitch down)
3 = { axis = "left_y", invert = true }      # throttle (stick up = more)
4 = { axis = "left_x" }                     # yaw

[mode]
channel = 5                  # Copter's default flight mode channel
start = 1165
buttons = { a = 1165, b = 1295, x = 1425, y = 1555, left_bumper = 1685, right_bumper = 1815 }

[keyboard]
ramp_seconds = 0.3
buttons = { a = "1", b = "2", x = "3", y = "4", left_bumper = "5", right_bumper = "6" }

[keyboard.axes]
# Up on a stick is negative, as in the browser Gamepad API.
left_y  = { negative = "w", positive = "s", holds = true }   # throttle keeps its value
left_x  = { negative = "a", positive = "d" }
right_y = { negative = "i", positive = "k" }
right_x = { negative = "j", positive = "l" }

[keyboard.hold_start]
left_y = 1.0                 # throttle starts fully low
```

- Defaults follow ArduPilot: roll or steering on channel 1, throttle on channel 3 [4], mode channel 8 on Rover [5] and 5 on Copter [6], slot pulse widths 1165 to 1815 µs [5].
- Car default: left stick X steers (channel 1), right trigger forward and left trigger reverse combine into throttle on channel 3, centred at 1500.
- Quad default is Mode 2: left stick throttle and yaw, right stick roll and pitch. Arming uses ArduPilot's stick gesture (throttle low, yaw right), as on a field transmitter.
- Keyboard axes ramp toward full deflection while a key is held and return to centre on release, except throttle on the quad, which holds its value.
- The file is the single place to change once the field transmitter layout is known.

#### 4.3 rc-bridge service

- Python, in the existing `gazebo` image, which has the `gz` tools it needs to pause and resume the world.
- One WebSocket per tab, bound to one vehicle; a second tab for the same vehicle is refused.
- Every 20 ms, for each vehicle with a live tab, it builds a 16-channel packet (32 bytes, little-endian uint16) and sends it to `127.0.0.1:<sitl_rc_port>`. SITL accepts 8 or 16 values per packet and treats 0 as "no change" [2].
- Controller loss is an error: if a tab's WebSocket closes, its gamepad disconnects, or no frame arrives within the timeout, the bridge logs an error for that vehicle, stops sending its packets and tells any open page. It then pauses Gazebo through the world control service (`/world/<world>/control`, pause). Both SITL instances run in lockstep with Gazebo over the JSON interface, so they stop with it and no vehicle moves on stale sticks. When the trainee reconnects and clears the error, the bridge resumes sending and unpauses the world.

#### 4.4 Compose changes

- New `rc-bridge` service with `network_mode: service:<gz service>` in the sim session, and a published `127.0.0.1:<port>` for the page.
- SITL commands are unchanged: they already listen on 5501 + 10 × instance [1], [2].

#### 4.5 Running a drive session

```bash
cd sim
./evadersim sim
./evadersim log
open http://localhost:8090/
```

- `./evadersim sim` is `docker compose -p sim --profile sim up -d`. It runs Gazebo, the quad (instance 0), the rover (instance 1), the companion, the rc-bridge and a `rover-model-spawner` service. `./evadersim log` follows container output. Logs also go to `sim/results/sim/session/`; no results or verdicts are written.
- The companion flies the quad. Take the sticks: the bridge moves an armed Guided quad to Loiter, and the goal server stops sending.
- The control page also serves four drone camera views as MJPEG at `/camera/<name>.mjpg`: straight-down RGB, straight-down IR, forward RGB and forward IR (`sim/evader_operator/camera.py`).
- `sim/evadersim-py/evadersim_py/rover_model_spawner.py` spawns the rover 3 m north and connects to the rover's autopilot on MAVLink TCP 5770; the rover's SITL does not boot until something connects there. It connects to the quad so that SITL boots, prints "the rover is yours", stays connected and logs the rover's status text.
- It does not wait for the rover to report pre-arm passing: the rover's parameters disable arming checks, so it never does, and it prints "Warning: Arming Checks Disabled".
- Only `rover-model-spawner`'s connection holds port 5770. A second observer connects to the rover's second serial port, 5772.

---

### 5. Alternatives

| Alternative | Why not chosen |
|:------------|:---------------|
| Reader on the Mac (pygame or MAVProxy joystick) sending UDP | Needs Python and packages installed on the Mac, which breaks "Docker only"; pygame also needs window focus or an environment flag [3]. |
| USB/IP passthrough into Docker Desktop | Needs a privileged helper container and only an emulated keyboard is documented; Bluetooth controllers can't use it [9]. |
| MAVLink RC_CHANNELS_OVERRIDE | A different path from a field receiver: GCS sysid filter, its own timeout and priority over real RC [7]. |
| Simulated CRSF receiver (`--serialN=sim:crsf`) | Closest to an ELRS/Crossfire field link [2], but the field protocol is unknown. Kept as a later option if the field uses CRSF. |

---

### 6. Verification

- Unit tests for the map: each axis, trigger, button and key produces the expected PWM, including inversion, ramping and mode slots.
- Packet test: the bridge sends 32-byte packets to the right port for each vehicle.
- Sim check, car: drive in MANUAL, switch to HOLD with the mapped button, confirm `RC_CHANNELS` and the mode in SITL telemetry.
- Sim check, quad: arm with the stick gesture, take off in Loiter, fly a box.
- Two tabs, two vehicles at once.
- Loss check: unplug the controller and close the tab; the bridge logs an error, the page shows it, the sim pauses, and it resumes after reconnecting.

---

### 7. Performance

At 50 Hz the bridge sends 2 × 32 bytes every 20 ms. The browser-to-bridge hop is localhost through Docker Desktop's port forwarding. Its added latency is not measured yet; compare it with the field link once the field radio is known.

---

### 8. Risks & Open Questions

- **Field layout unknown.** Transmitter, protocol, channel order and mode switches in the field are not specified. The map files use ArduPilot defaults until then.
- **Pause and resume.** The pinned SITL keeps the last PWM values when packets stop [2]; pausing Gazebo stops the vehicles because SITL runs in lockstep with it. Check that both SITLs ride through a long pause without their own timeouts tripping on resume, and that the companion and GCS tolerate it.
- **Gamepad API.** Browser Gamepad API support and the Xbox button layout in Safari and Chrome on macOS were not part of the research. Check before building.
- **Background tabs.** Browsers may throttle or stop gamepad reads in a hidden tab. Check whether two side-by-side tabs both keep streaming.
- **CRSF.** If the field uses ELRS or Crossfire, switching to the simulated CRSF receiver would match it more closely.

Open items from the drive session on the Mac (December 2, 2026):

- **Arming checks disabled (open).** The car's parameters disable arming checks, so quick arming is not evidence that its pre-arm checks pass.
- **Estimator fallback (open).** While driving, the car's attitude and position estimate fell back from EKF3 to DCM ("AHRS: DCM active"). This is consistent with the no-GPS setup; not investigated.
- **Fixed hover (open).** The quad hovers at a fixed point, so the car can drive out of the camera view.
- **Real Xbox controller (open).** The Gamepad API with a real Xbox controller in Safari and Chrome is not verified.
- **Background tabs (open).** Background tabs throttle the 50 Hz send, which would trip the 0.5 s controller timeout.
- **Quad tab mode switch (open).** When a quad tab connects, its mode switch may move the quad out of GUIDED. Untested.
- **Quad and two-seat checks (open).** Flying the quad by stick and driving both vehicles at once from two tabs are not verified.

---

### 9. Development Plan

| Phase | Delivers | Status |
|:------|:---------|:-------|
| 1. Bridge and map | rc-bridge service, map files, unit tests, keyboard via a test client | Complete |
| 2. Control page | Browser page with gamepad and keyboard, live channel display, four drone camera views (straight-down RGB measured at about 17 frames per second with the car in view) | Complete |
| 3. Compose and sim checks | Drive session stack (§4.5). Verified on the Mac: about 62 s from cold start to handover; the car arms by stick (throttle zero, steering right) in about 2 s; 4 s at 0.6 throttle moves it about 8 m north; controller loss pauses the world and reconnecting resumes it, repeatedly. Quad and two-seat checks open (§8). | Complete for the car |
| 4. Field layout | Update the maps (and the transport, if CRSF) once the field transmitters are known | Planned |

---

### 10. Revision History

| Revision | Date           | Author       | Description              |
|:---------|:---------------|:-------------|:-------------------------|
| 1.0 | December 1, 2026 | Claude Opus 5.5 | Drive session with drone camera views verified on the Mac; open items listed. |


---

## References

[1] ArduPilot, "libraries/AP_HAL_SITL/SITL_cmdline.cpp," *ArduPilot/ardupilot, master branch*. [Online]. Available: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_SITL/SITL_cmdline.cpp. Accessed: Nov. 28, 2026.

[2] ArduPilot, *ArduPilot (ArduRover V4.5.7), commit 5ddc3da537c569fbffc91fb2e70260e1ee7f61cd*, ver. 4.5.7, 2024. [Online]. Available: https://github.com/ArduPilot/ardupilot/tree/5ddc3da537c569fbffc91fb2e70260e1ee7f61cd. Accessed: Dec. 1, 2026.

[3] pygame, "pygame.joystick," *pygame v2.6.0 documentation*, 2023. [Online]. Available: https://www.pygame.org/docs/ref/joystick.html. Accessed: Nov. 30, 2026.

[4] ArduPilot Dev Team, "RC Input Channel Mapping (RCMAP)," *ArduPilot Rover Documentation*, 2024. [Online]. Available: https://ardupilot.org/rover/docs/common-rcmap.html. Accessed: Nov. 28, 2026.

[5] ArduPilot Dev Team, "RC Transmitter Flight Mode Configuration," *ArduPilot Rover Documentation*, 2024. [Online]. Available: https://ardupilot.org/rover/docs/common-rc-transmitter-flight-mode-configuration.html. Accessed: Nov. 28, 2026.

[6] ArduPilot Dev Team, "RC Transmitter Flight Mode Configuration," *ArduPilot Copter Documentation*, 2024. [Online]. Available: https://ardupilot.org/copter/docs/common-rc-transmitter-flight-mode-configuration.html. Accessed: Nov. 28, 2026.

[7] ArduPilot Dev Team, "RC Input (aka Pilot Input)," *ArduPilot Dev Documentation*, 2024. [Online]. Available: https://ardupilot.org/dev/docs/mavlink-rcinput.html. Accessed: Nov. 28, 2026.

[8] Docker Inc., "Port publishing and mapping," *Docker Docs*, 2025. [Online]. Available: https://docs.docker.com/engine/network/port-publishing/. Accessed: Nov. 28, 2026.

[9] Docker Inc., "Using USB/IP with Docker Desktop," *Docker Docs*, 2026. [Online]. Available: https://docs.docker.com/desktop/features/usbip/. Accessed: Nov. 28, 2026.
