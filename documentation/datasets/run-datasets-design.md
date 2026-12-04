# Run Datasets (run-datasets)

![Date Badge](https://img.shields.io/badge/Date-December_3,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

> **Not built (2026-12-04).** This is a design for work that is not in the tree yet. Runs today write the files listed in `../sitl.md`; no bag, manifest or dataset described here is recorded. See `../system.md`.

---

### 1. Introduction

Every sim run, training session and field run should leave behind data that can be learned from, not just a pass/fail line. This design describes what a run records and the datasets built from those records: the goals given to the vehicles, what the sensors read, and what went to the actuators.

The datasets should support five uses:

1. **Replace the companion with a learned or optimal model.** Train a blackbox policy on the companion's observations and outputs, then run it in the companion's place.
2. **Estimate dynamic parameters from field runs.** Fit vehicle models (quad and car) from what was commanded and how the vehicle moved.
3. **Build blackbox sim model cores.** Use the fitted parameters, and the datasets they came from, as vehicle models for the simulator.
4. **Validate and regress runs automatically.** Compute the same metrics for any sim or field run and compare against earlier runs.
5. **Replay field runs for end users.** Show a recorded field run without a Gazebo/SITL run behind it.

This is a design only. Nothing here has been built or run. Values that have not been measured are labeled unmeasured, and criteria that have not been set are labeled open.

---

### 2. Requirements

1. **Same recorder in sim and field.** The system under test records its own data the same way in both. Sim runs may add harness records on top; they never replace the companion's own record.
2. **Truth stays out of reach.** Ground truth is written only by the harness, outside the companion's mount (today the companion mounts only `results/<run>/<case>/companion` at `/log`). Truth is joined to the companion's record after the run, by an offline exporter.
3. **Goals, sensors, actuators.** Each run records the goals the companion received, the sensor data it used, its own outputs (setpoints and commands), and what the flight controllers sent to the motors and servos.
4. **Who was in control.** Each run records, per vehicle and per time interval, who had control: the companion (naming which user ran, for example the follow user), an operator on the RC receiver, a harness script, or RC override (a person taking over). The companion driving the car through an RC override message is the companion, not RC override. Learning datasets use this to drop intervals they must not learn from.
5. **No verdicts from watched sessions.** Training and other watched sessions produce records and metrics, never a set verdict. Only the scored profiles (find-car, track-car) write verdicts, as today.
6. **Self-describing.** A run folder can be read years later without the repo: message definitions, parameter files, software versions and the run's source (sim, training, field) are inside it.
7. **Field budget.** Recording must fit the Raspberry Pi 5's storage and CPU during a field run. The budget is unmeasured.

---

### 3. Technical Overview

A run produces one folder with up to four layers. The first two are the same in sim and field.

```mermaid
flowchart LR
    subgraph Companion [System under test, sim and field]
      BAG[ROS 2 bag, MCAP]
      FC[Flight controller logs, .bin via mavlink-router]
    end
    subgraph Harness [Sim only]
      TRUTH[truth.jsonl / Gazebo state log]
    end
    MAN[run.json manifest]
    BAG --> EXP[Offline exporter]
    FC --> EXP
    TRUTH --> EXP
    MAN --> EXP
    EXP --> LEARN[Episode dataset]
    EXP --> SYSID[System ID dataset]
    EXP --> METRICS[Run metrics and regression]
    BAG --> REPLAY[End-user replay]
    FC --> REPLAY
```

**Companion bag.** A `ros2 bag record` started by the companion launch, writing to `/log`. MCAP is the default rosbag2 storage in this ROS line [13], and MCAP files carry their message definitions, so they can be read outside ROS [14]. In the sim the recorder runs on sim time with `--use-sim-time` [13].

**Flight controller logs.** ArduPilot's onboard log has the motor and servo outputs (RCOU), the RC input (RCIN) [2], and on the car the throttle and steering messages (THR, STER) and guided targets (GUIP) [3]. ArduPilot can send this log over MAVLink instead of, or as well as, a file (`LOG_BACKEND_TYPE` bit 1) [1], and mavlink-router, which the companion already runs, can write ArduPilot logs as `.bin` files and telemetry as `.tlog` [11], [12]. That keeps the flight controller logs in the companion's `/log` in sim and field alike.

**Harness truth (sim only).** The existing `truth.jsonl` from `harness/truth_logger.py`, and optionally Gazebo's state log (`--record`, which stores entity poses) [17]. Both stay in the harness part of the run folder.

**Manifest.** A `run.json` written at the start and closed at the end of each run (section 4.4).

---

### 4. Architecture

#### 4.1 What the companion bag records

| Group | Topics (today's names) | Notes |
|:--|:--|:--|
| Goals | `/uav/goal_server/hover_at` action status and feedback | Whether rosbag2 in Jazzy records the goal request itself (a service call inside the action) is open. If not, the goal server should publish each accepted goal on a topic. |
| Sensors | `/uav/bore_ir/camera_info`, `/uav/bore_ir/image_raw` (rate-limited, see 4.5), mavros `imu`, `local_position/pose`, `state` | Forward cameras added when they exist. |
| Perception and estimates | `/uav/beacon/observation`, `/ugv/odom`, `/ugv/track_status`, `/tf`, `/tf_static` | Same data the harness estimate recorder reads today. |
| Companion outputs | `/uav/setpoint_position/local`, car setpoints when the companion drives the car | These are the "actions" for learning. |
| Actuator outputs and RC input | `/uav/rc/out`, `/uav/rc/in`, `/ugv/rc/out`, `/ugv/rc/in` | mavros publishes these from `SERVO_OUTPUT_RAW` and `RC_CHANNELS` [10] at the rate set by `SRn_RC_CHAN` [4]. Not published today: neither mavros allowlist includes `rc_io`. |
| Clock | `/clock` in sim | |

The bag is the companion's view. The dataflash `.bin` is the flight controllers' view at their own log rate, and is the better source for system identification.

#### 4.2 Flight controller logs

- Set `LOG_BACKEND_TYPE` to include MAVLink on both vehicles and point mavlink-router's `Log` at `/log/fc` [1], [11]. `LogMode = while-armed` limits size; `always` plus `LOG_DISARMED 1` keeps pre-arm data, which ArduPilot Replay needs (`LOG_REPLAY 1`) [1], [5], [12].
- Open: mavlink-router picks one flight controller to log from (`LogSystemId`, or the first heartbeat) [12]. With the quad and the car behind one router, the car's log may need a second router instance or the car's own SD card.
- Open: the sim sets `LOG_BACKEND_TYPE 0` because file logging aborts this SITL build with SIGFPE (`sim/params/sitl_nolog.parm`). Whether the MAVLink backend avoids that crash is unknown until tried. Until then the sim has no dataflash logs, only the mavros topics.
- These settings belong in the field-shared param files (`ugv.parm`, and a quad file that does not exist yet), not in the sim-only files.

#### 4.3 Harness records (sim only)

Unchanged: `truth.jsonl`, `estimates.jsonl`, `case.json`, the scenario logs. Gazebo's state log is optional; it records poses, not sensors, and cannot record and play back at the same time [17]. Gazebo transport topics can also be logged to an SQLite file with `gz log record` [16]. The harness also records the scenario's own inputs, for example the track-car driver's stick commands, so the car's "who was in control" interval says "harness script".

#### 4.4 The manifest, run.json

- Run id, source (`sim`, `training`, `field`), profile and case, start and end time (wall clock and sim time).
- Software: repo commit, image digests, ArduPilot version, the parameter files loaded and their hashes.
- World and vehicles: world file, model files, camera mount file used.
- Control intervals per vehicle: start, end, who (companion with the user's name, operator on RC receiver, harness script, RC override by a person). The host runner writes the same field (`evader_py.scenario`).
- Verdict policy: `scored` (find-car, track-car) or `unscored` (smoke, training, field). Exporters refuse to write a verdict for an unscored run.
- Contents: list of files with sizes and which layer each belongs to (companion, flight controller, harness).

Who writes it: the harness in sim, a small field script on the Pi in the field. The companion does not need to know the run's source.

#### 4.5 Camera data and size

The bore IR camera in the sim is 1280 x 800, 8-bit mono, at 30 Hz (`iris_downcam/model.sdf`). Raw, that is 1,024,000 bytes per frame, about 30.7 MB/s, about 110 GB per hour. Proposal: always record `BeaconObservation` (pixel centroids, LED ids, pose); record raw frames at a reduced rate, or only in windows around lost tracks. The rate is open; the Pi's write speed and storage are unmeasured.

#### 4.6 Time

- Sim: everything on Gazebo sim time; the bag records with `--use-sim-time` [13]; truth is stamped in sim time already.
- Field: ROS on system time; ArduPilot logs stamp time since boot. Aligning the two (mavros `sys_time`, MAVLink `SYSTEM_TIME`/`TIMESYNC`) is open and needs checking against what the logs actually contain before it is relied on.

#### 4.7 Datasets built from a run

All of these are built after the run by an offline exporter that reads a run folder. None runs inside the companion.

1. **Episode dataset (learning).** One episode per goal. Each step holds the companion's observation, the goal, the companion's action (its setpoint), and first/last/terminal flags, following RLDS's step layout (`is_first`, `is_last`, `is_terminal`, `observation`, `action`) [15]. Truth goes in separate label columns used only for rewards and scoring offline; it is never an observation. Steps where the companion was not in control of that vehicle are dropped, and nothing is trained on RC override intervals.
2. **System ID dataset.** Per vehicle: actuator outputs (RCOU, or `rc/out`) against measured motion (IMU, attitude, local position; in sim also truth). For the quad, ArduPilot's System ID mode injects frequency sweeps and logs them for model identification [6], [7], and only flights with good input/output coherence are used [7]. The quad rows are the fit for `../simulation/quad-plant-design.md` (velocity lag and drag). For the car no equivalent mode was found; excitation would be scripted drives over the RC receiver port in the sim and driven patterns in the field.
3. **Model cores.** Fitted parameters plus the ids of the datasets they came from and their validation error against held-out runs, the way ArduPilot's model is checked against measured rates from real flight [7]. A sim model core is tagged with whether it was fitted to sim or field data.
4. **Run metrics and regression.** The existing evaluators (`eval/find_car.py`, `eval/track_car.py`) read the exported tables instead of their own JSON lines. Each run gets a metrics file; regression compares it with earlier runs of the same profile and case. Thresholds are open; the find-car tolerance is still the placeholder.
5. **End-user replay.** First step: open the MCAP and `.bin` in existing viewers. PlotJuggler reads MCAP [18]; UAV Log Viewer reads dataflash and telemetry logs [19]. A replay page built for the project (3D view of quad and car, camera frames, track state) is a later step. `ros2 bag play --clock` can also feed recorded sensor topics back into the perception and estimator nodes to re-run them on field data [13]; that is open-loop, so it re-runs estimation but cannot test control.

---

### 5. Alternatives

- **Keep the custom JSON lines.** Simple, already scored by the evaluators, but each new field needs harness code, and the format is not usable by replay tools. Keep them as exported tables, not as the record.
- **Telemetry logs only (`.tlog`).** Recorded by a ground station or router from the telemetry link [8], [9]; easier than dataflash, but limited to stream rates; actuator outputs arrive at `SRn_RC_CHAN` rate [4]. Kept as a fallback.
- **Gazebo state log for replay.** Only poses, sim only [17]; does not help field replay.
- **Recording on a ground station instead of the Pi.** Depends on the radio link; field logs would have gaps when the link drops. Not chosen.

---

### 6. Verification

- A smoke run leaves a bag in `companion/` with every topic in section 4.1 and a `run.json`, and no harness file appears under `companion/`.
- The exporter rebuilds `estimates.jsonl` from the bag and the evaluator gives the same numbers as from the harness recorder for the same run.
- An exporter given an unscored run refuses to write a verdict.
- A field-like check on the Pi: recording rate and disk use over a run of planned length. Budget open.

---

### 7. Risks and Open Questions

1. Whether rosbag2 on Jazzy records action goal requests, or the goal server needs to publish goals.
2. Whether the MAVLink log backend works in this SITL build (file logging crashes it today).
3. One mavlink-router logging two flight controllers.
4. Clock alignment between ROS time and ArduPilot time since boot in the field.
5. Raw camera frame rate to record, and the Pi's storage and write budget (unmeasured).
6. Whether operator-driven car intervals may be used for the car's system ID and as "environment" data for the tracking policy. My reading of the rule is that nothing trains a policy on RC override; operator driving on the receiver port is the car's normal manual mode. Your call.
7. A car excitation procedure for system ID (no ArduPilot mode found for Rover).
8. Dataset storage outside the repo (results are gitignored), and naming and versioning of exported datasets.

---

### 8. Development Plan

1. Add `rc_io` to both mavros allowlists and a `ros2 bag record` to the companion launch writing to `/log`. Check on a smoke run.
2. Add `run.json` from the harness, with control intervals from the scenarios and the training bridge.
3. Try the MAVLink log backend in SITL with mavlink-router logging; report before changing anything if it fails.
4. Write the exporter and switch the two evaluators to read its tables.
5. Episode and system ID exports.
6. Replay: viewers first, a project replay page later.

---

### 9. Revision History

| Revision | Date | Author | Description |
|:--|:--|:--|:--|
| 0.1 | December 3, 2026 | Claude Opus 5.5 | First draft for review. |
| 0.2 | December 3, 2026 | Claude | Companion users named in the control interval; quad system-ID rows fit the quad plant (Mr Scott, December 3). |

---

## References

[1] ArduPilot Dev Team, "libraries/AP_Logger/AP_Logger.cpp," *ArduPilot/ardupilot, master branch*, 2026. [Online]. Available: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Logger/AP_Logger.cpp. Accessed: Dec. 3, 2026.

[2] ArduPilot Dev Team, "libraries/AP_Logger/LogStructure.h," *ArduPilot/ardupilot, master branch*, 2026. [Online]. Available: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Logger/LogStructure.h. Accessed: Dec. 3, 2026.

[3] ArduPilot Dev Team, "Rover/Log.cpp," *ArduPilot/ardupilot, master branch*, 2026. [Online]. Available: https://github.com/ArduPilot/ardupilot/blob/master/Rover/Log.cpp. Accessed: Dec. 3, 2026.

[4] ArduPilot Dev Team, "libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp," *ArduPilot/ardupilot, master branch*, 2026. [Online]. Available: https://github.com/ArduPilot/ardupilot/blob/master/libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp. Accessed: Dec. 3, 2026.

[5] ArduPilot Dev Team, "Testing with Replay," *ArduPilot Dev Documentation*, 2024. [Online]. Available: https://ardupilot.org/dev/docs/testing-with-replay.html. Accessed: Dec. 3, 2026.

[6] ArduPilot Dev Team, "System Identification Mode," *ArduPilot Copter Documentation*, 2024. [Online]. Available: https://ardupilot.org/copter/docs/systemid-mode.html. Accessed: Dec. 3, 2026.

[7] ArduPilot Dev Team, "Identification of a Multicopter," *ArduPilot Copter Documentation*, 2024. [Online]. Available: https://ardupilot.org/copter/docs/systemid-model-development.html. Accessed: Dec. 3, 2026.

[8] ArduPilot Dev Team, "Logs," *ArduPilot Copter Documentation*, 2024. [Online]. Available: https://ardupilot.org/copter/docs/common-logs.html. Accessed: Dec. 3, 2026.

[9] ArduPilot Dev Team, "Logfiles," *MAVProxy Documentation*, 2024. [Online]. Available: https://ardupilot.org/mavproxy/docs/getting_started/logfiles.html. Accessed: Dec. 3, 2026.

[10] MAVROS, "mavros/src/plugins/rc_io.cpp," *mavlink/mavros, ros2 branch*, 2026. [Online]. Available: https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/rc_io.cpp. Accessed: Dec. 3, 2026.

[11] mavlink-router, "README.md," *mavlink-router/mavlink-router*, 2026. [Online]. Available: https://github.com/mavlink-router/mavlink-router. Accessed: Dec. 3, 2026.

[12] mavlink-router, "examples/config.sample," *mavlink-router/mavlink-router*, 2026. [Online]. Available: https://github.com/mavlink-router/mavlink-router/blob/master/examples/config.sample. Accessed: Dec. 3, 2026.

[13] rosbag2, "README.md (jazzy branch)," *ros2/rosbag2*, 2026. [Online]. Available: https://github.com/ros2/rosbag2/blob/jazzy/README.md. Accessed: Dec. 3, 2026.

[14] J. Smith, "MCAP as the ROS 2 Default Bag Format," *Foxglove Blog*, 2022. [Online]. Available: https://foxglove.dev/blog/mcap-as-the-ros2-default-bag-format. Accessed: Dec. 3, 2026.

[15] Google Research, "README.md," *google-research/rlds*, 2026. [Online]. Available: https://github.com/google-research/rlds. Accessed: Dec. 3, 2026.

[16] Open Robotics, "Gazebo Transport: Logging," *Gazebo Transport 13.7.0 API documentation*, 2026. [Online]. Available: https://gazebosim.org/api/transport/13/logging.html. Accessed: Dec. 3, 2026.

[17] Open Robotics, "Gazebo Sim: Logging," *Gazebo Sim 8.15.0 API documentation*, 2026. [Online]. Available: https://gazebosim.org/api/sim/8/log.html. Accessed: Dec. 3, 2026.

[18] PlotJuggler, "README.md (main-4.x)," *PlotJuggler/PlotJuggler*, 2026. [Online]. Available: https://github.com/PlotJuggler/PlotJuggler. Accessed: Dec. 3, 2026.

[19] ArduPilot Dev Team, "README.md," *ArduPilot/UAVLogViewer*, 2026. [Online]. Available: https://github.com/ArduPilot/UAVLogViewer. Accessed: Dec. 3, 2026.
