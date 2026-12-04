# Concept of Operations (ConOps): Air-to-Ground Cooperative Navigation System

> **Parked (2026-12-04).** The only scenario writeup, kept for scenarios and failsafes. It does not describe the running system: the altimeter, the 850-or-940 nm choice and the car commands from the companion are not in the code. The car carries 850 nm stand-ins and the companion sends the car no commands. See [`system.md`](system.md).

## 1. System Overview & Purpose
The objective of this project is to establish a cooperative, multi-domain robotic system consisting of an Unmanned Aerial Vehicle (UAV—Pixhawk-based quadcopter running ArduCopter) and an Unmanned Ground Vehicle (UGV—1/8 scale off-road RC car equipped with a Pixhawk running ArduRover). 

The UAV acts as an elevated "eye-in-the-sky" sensor platform and mission coordinator. Operating **without relying on UGV GPS**, the UAV tracks the UGV from above using vision supplemented by active infrared (IR) emitters, processes the terrain/environment, and transmits real-time MAVLink navigation commands to guide the UGV along a user-defined or preprogrammed path.

---

## 2. System Elements
* **Aerial Segment (UAV):** Pixhawk-controlled quadcopter (ArduCopter) equipped with a downward-facing camera (visible/IR-capable), companion computer (e.g., Raspberry Pi 5 or NVIDIA Jetson), GPS/compass/altimeter, and air-to-ground data link.
* **Ground Segment (UGV):** 1/8 scale off-road RC chassis equipped with:
  * **Flight Controller:** Pixhawk running **ArduRover** (leveraging onboard IMU/gyro/compass for inner-loop stabilization and heading rate control, without requiring a GPS lock).
  * **Active Tracking Beacon:** Asymmetric constellation of high-power IR LEDs (e.g., $850\text{nm}$ or $940\text{nm}$) mounted on the chassis roof/roll cage to provide unambiguous 2D position and heading ($\psi$) extraction under varying lighting and dust conditions.
  * **Actuation:** Steering servo and brushless ESC driven directly by the UGV Pixhawk PWM outputs.
* **Control Segment (GCS):** Ground Control Station (laptop/tablet running Mission Planner, QGroundControl, or a custom UI) used for mission planning, path definition, telemetry monitoring, and emergency overrides.
* **Communications Architecture:**
  * *GCS $\leftrightarrow$ UAV:* High-bandwidth link (Wi-Fi/LTE/900MHz-2.4GHz telemetry) for path uploads, video streaming, and command/control.
  * *UAV $\leftrightarrow$ UGV:* Low-latency MAVLink telemetry link (e.g., 915MHz SiK radios, ESP-NOW MAVLink bridge, or local Wi-Fi mesh) connecting the UAV companion computer to the UGV Pixhawk `TELEM` port.
  * *GCS $\rightarrow$ UGV (Safety):* Direct manual RC receiver connected to the UGV Pixhawk `RCIN` for instant manual takeover.

---

## 3. Operational Modes
1. **Manual / Failsafe Mode:** Human operators retain direct RC control over both the UAV (Loiter/Stabilize) and UGV (ArduRover `MANUAL` mode). Immediate override priority.
2. **Preprogrammed Path Mode:** A static path (defined in local coordinates or relative to an anchor frame) is uploaded to the UAV prior to launch. The UAV autonomously tracks the UGV's IR/visual signature and issues MAVLink guidance commands to keep the UGV on the predetermined track.
3. **Dynamic / Interactive Path Mode:** The operator draws or updates waypoints in real-time on the GCS using the UAV's live video feed (click-to-go or draw-path), and the UAV guides the UGV accordingly.
4. **Autonomous Exploration / Scouting (Future State):** The UAV identifies navigable terrain via computer vision and dynamically generates safe paths for the UGV without pre-mapped waypoints.

---

## 4. Mission Scenarios

### Scenario 1: Preprogrammed Waypoint Traversal (Baseline)
* **Objective:** Guide the UGV along a predefined off-road course using the UAV for vision/IR localization and course correction, completely independent of UGV GPS.
* **Pre-Mission:** Operator defines a path on the GCS (either georeferenced using the UAV's GPS or anchored to a visual landmark/home origin) and uploads it to the UAV's companion computer.
* **Execution:**
  1. UAV takes off and climbs to a designated operational altitude (e.g., $15\text{m} - 30\text{m}$ AGL) to keep the operating area within the camera's Field of View (FoV).
  2. UGV Pixhawk is armed in `GUIDED` mode (configured for non-GPS navigation via `AHRS_EKF_TYPE` / external velocity or attitude/throttle control).
  3. UAV camera acquires visual/IR lock on the UGV's asymmetric IR beacon pattern, extracting exact pixel coordinates $(u, v)$ and chassis orientation ($\psi_{img}$).
  4. UAV companion computer projects the UGV's pose onto the ground plane, computes cross-track error against the path, and sends MAVLink velocity/yaw-rate (`SET_POSITION_TARGET_LOCAL_NED`) or attitude/throttle (`SET_ATTITUDE_TARGET`) messages to the UGV Pixhawk at $10\text{Hz} - 20\text{Hz}$.
  5. UGV Pixhawk executes inner-loop steering/throttle control until reaching the final waypoint.
* **Success Criteria:** UGV completes the course within an acceptable cross-track error margin (e.g., $< 0.5\text{m}$) despite dust, shadows, or GPS-denied ground conditions.

### Scenario 2: Dynamic "Click-to-Navigate" via Live Video Feed
* **Objective:** Direct the UGV through complex or unmapped terrain in real-time using the UAV's live overhead perspective.
* **Execution:**
  1. UAV hovers in a loiter/position-hold state over the area of interest, streaming low-latency video to the GCS.
  2. Operator views the terrain from above, identifies a target destination or safe corridor, and clicks/draws a path directly on the video feed interface.
  3. GCS transmits the screen-space path to the UAV companion computer. (Note: Because both the UGV and target path are observed in the *same* camera frame, relative visual servoing minimizes projection errors).
  4. UAV continuously tracks the UGV's IR signature and dynamically updates MAVLink guidance commands to steer it along the drawn path.
* **Success Criteria:** Operator can seamlessly re-route the UGV around unexpected terrain features with minimal latency.

### Scenario 3: Active UAV Tracking ("Follow-Me" Overwatch)
* **Objective:** Enable long-range UGV traversal that exceeds the static camera FoV of a stationary hovering UAV.
* **Execution:**
  1. UGV begins traversing a long trail or multi-waypoint route.
  2. As the UGV's IR beacon approaches the edge of the UAV camera's FoV (e.g., outer $20\%$ margin), the UAV companion computer sends velocity commands to the UAV Pixhawk to translate and keep the UGV centered in the frame.
  3. UAV maintains relative positioning above the UGV while simultaneously projecting the forward path into the current camera frame and sending MAVLink guidance commands down to the UGV.
* **Success Criteria:** UAV maintains continuous IR/visual lock on the UGV across distances exceeding $200\text{m}$ without losing tracking or colliding with overhead obstacles.

### Scenario 4: Dynamic Obstacle Avoidance & Re-routing
* **Objective:** Safely navigate the UGV around sudden or unmapped ground hazards (e.g., rocks, ruts, puddles, moving objects) detected from the air.
* **Execution:**
  1. During Scenario 1 or 3, the UAV's onboard vision system detects an obstacle intersecting the UGV's planned path.
  2. UAV sends a zero-velocity / `HOLD` MAVLink command to the UGV Pixhawk if collision is imminent.
  3. UAV's path planner computes a local detour around the hazard based on overhead segmentation/obstacle mapping.
  4. UAV guides the UGV along the detour and merges it back onto the primary path.
* **Success Criteria:** UGV avoids the obstacle with zero collisions and resumes the primary mission autonomously.

---

## 5. Failsafes & Contingency Procedures
* **Loss of UGV Visual/IR Lock:** If the UAV loses sight of the UGV's IR beacon for $> 0.5\text{s}$, the UAV immediately transmits a zero-throttle / `HOLD` MAVLink command to the UGV. The UAV ascends slightly to widen its FoV and cycles exposure/gain to re-acquire the IR signature.
* **Air-to-Ground MAVLink Drop:** ArduRover is configured with a strict GCS/MAVLink failsafe (`FS_GCS_ENABLE = 1` with a $0.5\text{s} - 1.0\text{s}$ timeout). If heartbeats or `GUIDED` setpoints cease, the UGV Pixhawk automatically transitions to `HOLD` (neutral throttle and steering).
* **UAV Low Battery / RTL:** If the UAV triggers a Return-to-Launch (RTL) failsafe, the companion computer broadcasts a final `HOLD` mode command to the UGV Pixhawk and alerts the GCS operator before ascending and returning home.
* **UGV Rollover / Stuck Condition:** Using the UGV Pixhawk's onboard accelerometer/IMU telemetry (streamed back over MAVLink), if roll/pitch exceeds $60^\circ$ (rollover) or the UAV observes zero displacement despite active throttle commands for $> 3\text{s}$, the UAV halts commands and flags a `UGV_IMMOBILIZED` warning on the GCS.

---

## 6. Key Technical & Architectural Details (Dual-Pixhawk + IR Vision)
1. **Asymmetric IR Constellation Design:** Using at least 3–4 IR LEDs arranged in an asymmetric geometry (e.g., an isosceles triangle or 'T' shape) allows single-frame 2D pose estimation $(x, y, \psi)$ without relying on optical flow or frame-to-frame velocity history to determine which way the car is facing.
2. **Camera Optical Filtering:** Using a camera with an IR-pass filter (e.g., $850\text{nm}$ bandpass) or dual-sensor setup (RGB for terrain/GCS view + monochrome IR-filtered for tracking) eliminates false positives from sunlight glare, shadows, and dust clouds kicked up by the 1/8 scale tires.
3. **ArduRover Non-GPS `GUIDED` Configuration:** Because the UGV has no GPS, the UGV Pixhawk should be driven via `SET_ATTITUDE_TARGET` (commanding target yaw rate and throttle directly from the UAV's visual servoing loop) or fed synthetic local position/velocity estimates via MAVLink (`VISION_POSITION_ESTIMATE` / `VISION_SPEED_ESTIMATE`) so ArduRover's EKF3 can run standard waypoint/velocity control natively.