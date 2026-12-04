# Operator input

Keyboard and Xbox-controller input for the browser session. Each operator's input
reaches the vehicle as RC receiver input on the SITL RC port (5501 for the
quad, 5511 for the car), the same path a receiver uses on the real flight
controller. It never uses MAVLink RC override, and it writes no results or
verdicts; it only logs.

The page reads each vehicle's third MAVLink port (5763 for the quad, 5773
for the car; SITL serves one client per port and the companion's
mavlink-router holds the second, 5762 and 5772) for the armed flag and the current flight mode, and names the
six mode-switch positions from that vehicle's mode parameters. A position
whose parameter is not a flight mode is shown as "no mode". That connection
sends heartbeats and parameter reads only.

| File | Role |
| :--- | :--- |
| `maps/car.toml`, `maps/quad.toml` | Channel layout, mode-switch buttons and keyboard keys per vehicle. ArduPilot defaults until the field transmitter layout is known. |
| `channel_map.py` | Turns controller state into 16 channel pulse widths and the SITL packet. |
| `bridge.py` | WebSocket server for the control page; sends packets at 50 Hz; pauses Gazebo on a controller error. |
| `websocket.py` | Minimal WebSocket support (standard library only). |
| `test_client.py` | Scripted stand-in for the control page. |
| `camera.py` | Serves the drone's camera views to the control page as MJPEG. |
| `fpv.py` | Straight-down RGB view for the page: the whole frame, lightly smoothed (no crop or zoom). |
| `session.py` | Parks the car, connects both autopilots, then logs. The companion flies the quad. |

Controller loss is a simulator error. If a page disconnects, its gamepad is
unplugged, or no input arrives for 2 s (`--timeout`), the bridge stops
sending that vehicle's input and pauses the world. Input arriving again
clears the error and resumes the world. Release control is not a loss: that
vehicle holds neutral sticks and the world keeps running, so the other
vehicle can be taken. Taking an armed quad that is in Guided selects Loiter
and centers the throttle, which holds the hover and flies from the sticks.

Run from `sim/` (Python 3.11 or newer, standard library only):

```bash
python3 -m rc_input.bridge --map rc_input/maps/quad.toml --map rc_input/maps/car.toml
python3 -m rc_input.test_client --vehicle car --keys w d --seconds 2
python3 -m unittest discover -s rc_input/tests -t .
```

## Browser session

Drive the car from the browser while watching the drone's camera. From `sim/`:

```bash
./evader sim
```

That is `docker compose -p sim --profile sim up`. `./evader stop` stops it. The companion flies the quad. Stop `/uav/position_controller` to take the sticks.

Then open http://localhost:8090/. The page shows four drone camera views
(`/camera/<name>.mjpg`): straight-down RGB, straight-down IR, forward RGB and
forward IR. The straight-down RGB view is the companion FPV picture: the crop stays
centered on the car, so the quad's bounce does not move it. Logs go to
`sim/results/sim/session/`; nothing else is written.

`session.py` spawns the car 3 m north and connects to the car's autopilot on
MAVLink TCP 5770 first, because the car's SITL does not boot until something
connects there. It then connects to the quad so that SITL boots, and the companion
flies it. It prints "the car is yours", stays connected and logs the car's status
text. It does not wait
for pre-arm to pass: the car's parameters disable arming checks, so it never
reports that ("Warning: Arming Checks Disabled"). Only the session holds port
5770; a second observer uses the car's third serial port, 5773.

On the Mac, handover comes about 62 s after `up`. Arm the car with throttle at
zero and steering held right.

Open items:

- Arming checks are disabled in the car's parameters, so quick arming says nothing about pre-arm checks.
- While driving, the car's estimate fell back from EKF3 to DCM ("AHRS: DCM active"), likely from the no-GPS setup; not investigated.
- A real Xbox controller in Safari or Chrome is not verified yet.
- A background tab's send falls to about 1 Hz. The 2 s timeout tolerates that; a hidden tab that stops sending still pauses the world.
- Taking the armed quad selects Loiter. The other switch positions still change mode.
