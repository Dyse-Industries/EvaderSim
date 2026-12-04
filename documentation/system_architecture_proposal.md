# System Architecture Proposal: Air-to-Ground Cooperative Navigation

> **Retired (2026-12-04).** Not a description of what runs. Kept for hardware rationale only. The software that runs is [`system.md`](system.md); where they differ (baro fusion, Pure Pursuit, car guidance from the companion), the code and `system.md` are right.

## 1. High-Level System Block Diagram

The architecture decouples high-level perception and guidance (executed on the UAV companion computer) from low-level vehicle stabilization and actuator control (executed on the respective Pixhawk flight controllers).

```text
+-----------------------------------------------------------------------------------+
|                               GROUND CONTROL STATION                              |
|  [Mission Planner / QGC / Custom Web UI]  <--- Video & Telemetry / Path Upload    |
+-----------------------------------------------------------------------------------+
                                        ^  |
                                        |  | 5.8GHz Wi-Fi (video + MAVLink)
                                        |  v
+-----------------------------------------------------------------------------------+
|                                AERIAL SEGMENT (UAV)                               |
|                                                                                   |
|  +-----------------------+      USB 3       +----------------------------------+  |
|  | USB Camera Suite      | ---------------> | Companion Computer               |  |
|  | - Bore IR (OV9281 GS, |      USB 2       | (Raspberry Pi 5, 8GB)            |  |
|  |   mono, 850nm BPF)    | ---------------> |                                  |  |
|  | - Bore RGB (UVC H.264)|                  |  1. IR Blob Detect + PnP Pose    |  |
|  | - Fwd RGB x1-2 (UVC,  |                  |  2. Height Fusion (Baro + PnP)   |  |
|  |   later phase)        |                  |  3. Path Follower / Pure Pursuit |  |
|  +-----------------------+                  |  4. MAVLink Router (mavlink-router)|  |
|                                             |  5. Video Relay (H.264 passthru) |  |
|  +-----------------------+    UART/MAVLink  |                                  |  |
|  | UAV Pixhawk           | <--------------> |                                  |  |
|  | (ArduCopter)          |                  +----------------------------------+  |
|  | - GPS / Compass       |                                    ^                   |
|  | - IMU / Baro          |                                    | 915MHz SiK /      |
|  +-----------------------+                                    | ESP-NOW Bridge    |
+---------------------------------------------------------------|-------------------+
                                                                | MAVLink v2
                                                                v
+-----------------------------------------------------------------------------------+
|                                GROUND SEGMENT (UGV)                               |
|                                                                                   |
|  +-----------------------+                  +----------------------------------+  |
|  | Asymmetric IR Beacon  |                  | UGV Pixhawk (ArduRover)          |  |
|  | - 4-5x 850nm High-Pwr |                  | - EKF3 (No-GPS / Vision-Fed)     |  |
|  |   IR LEDs (Roof Rack) |                  | - Inner-Loop Yaw/Speed Control   |  |
|  +-----------------------+                  +----------------------------------+  |
|                                                  |            |            ^      |
|                                             PWM1 |       PWM3 |       RCIN |      |
|                                                  v            v            |      |
|                                             [Steering]   [Brushless]  [Manual RC] |
|                                             [ Servo  ]   [   ESC   ]  [Receiver ] |
+-----------------------------------------------------------------------------------+
```

---

## 2. Subsystem Breakdown

### 2.1 Aerial Segment (UAV)
* **Flight Controller (ArduCopter):** Handles flight stabilization, GPS/compass navigation, and altitude hold. Streams its real-time pose (position $(X_{uav}, Y_{uav}, Z_{uav})$, attitude $(\phi, \theta, \psi_{uav})$ as `ATTITUDE_QUATERNION`, and barometric relative altitude from `GLOBAL_POSITION_INT.relative_alt`) to the companion computer at $50\text{Hz}$ via `TELEM2` ($921600\text{ baud}$).
* **Height Above Ground (no rangefinder):** No LiDAR is carried. Height above the UGV is estimated by fusing two sources (see Section 3.3):
  * ArduCopter barometric altitude relative to the takeoff point (smooth, drifts roughly $0.5\text{m} - 2\text{m}$ per flight and does not see terrain changes).
  * Range to the beacon from PnP on the known LED layout (unbiased, noisy at altitude, measures the height that actually matters: drone to car).

  This works because the bore cameras look straight down: a height error $\delta h$ moves the estimated UGV position by only about $\delta h \cdot \tan(\alpha)$, where $\alpha$ is the UGV's angle off nadir. Near the image center that error is close to zero, and the guidance keeps the UGV in the inner part of the frame (Scenario 3). Heading does not depend on height at all.
* **Optical Payload (USB, low cost):** All cameras are UVC USB devices hard-mounted to the airframe on a vibration-damped plate (no gimbal; attitude is compensated in software).

  | Camera | Role | Suggested part (or equivalent) | Port | Notes |
  | :--- | :--- | :--- | :--- | :--- |
  | **Bore IR** | UGV beacon tracking | USB OV9281 module: $1280\times800$, mono, **global shutter**, UVC, M12 lens | USB 3 | $850\text{nm}$ narrow bandpass filter, approx. $60^\circ$ HFOV lens. Global shutter is required so vibration and yaw don't skew the constellation. Short fixed exposure. |
  | **Bore RGB** | Operator video, Scenario 2 click-to-navigate, later terrain segmentation | USB UVC camera with **onboard H.264 output** (1080p, IMX291/IMX323 class) | USB 2 | Onboard H.264 lets the Pi pass video to the GCS without encoding it (the Pi 5 has no hardware H.264 encoder). Mounted next to and parallel with the IR camera. |
  | **Forward RGB (x1-2)** | Look-ahead hazards (Scenario 4) and UAV obstacle awareness during follow (Scenario 3) | Generic UVC MJPEG camera, 720p-1080p | USB 2 | Added in Phase 4. Pitched approx. $30^\circ - 45^\circ$ below horizontal in hover. |

  * **Lens and altitude:** with a $60^\circ$ lens on the $1280\text{ px}$ OV9281 at $20\text{m}$ AGL, the ground footprint is about $23\text{m}$ wide, one pixel is about $1.8\text{cm}$, and a $0.33\text{m}$ beacon spans about $18\text{ px}$. At $30\text{m}$ the beacon drops to about $12\text{ px}$, so $15\text{m} - 25\text{m}$ AGL is the planned working band.
  * **IR-to-RGB calibration:** the two bore cameras are calibrated together (intrinsics for each plus the fixed IR-to-RGB rotation and offset) so a click on the RGB video maps exactly into the IR tracker's frame.
  * **Timestamps:** USB cameras can't be hardware-triggered, so each frame is stamped with its V4L2 buffer timestamp (monotonic clock), corrected by a measured fixed camera latency, and matched to UAV attitude interpolated at that time. The companion clock is mapped to the Pixhawk clock with MAVLink `TIMESYNC`.
* **Companion Computer:** Raspberry Pi 5 ($8\text{GB}$) with active cooler. Runs a Python/C++ pipeline using OpenCV and `pymavlink` / `MAVSDK` (ROS 2 optional). Budget: IR blob detection and PnP at $60\text{Hz}$ on $1280\times800$ mono is light. RGB video is relayed as H.264 without re-encoding. Segmentation on the forward cameras, if added, runs at low rate or is deferred.
  * **USB budget:** the Pi 5 has 2x USB 3 and 2x USB 2 ports. The bore IR camera sits alone on a USB 3 port (raw mono $1280\times800$ at $60\text{fps}$ is about $61\text{MB/s}$). Compressed RGB streams share the USB 2 ports.
  * **Power:** Pi 5 needs a clean $5\text{V}/5\text{A}$ BEC from the flight battery. Cameras draw from the Pi's USB budget, so enable the higher USB current limit and confirm all cameras enumerate under load.

### 2.2 Ground Segment (UGV - 1/8 Scale Off-Road Chassis)
* **Flight Controller (ArduRover):** Mounted on vibration-damping foam inside the chassis receiver box. Provides:
  * **Inner-loop heading stabilization:** Uses its onboard gyro/accelerometer to reject bumps, ruts, and oversteer on loose dirt without waiting for slow visual updates from the drone.
  * **Hardware failsafes:** Native `RCIN` override and MAVLink heartbeat timeout.
  * **Compass disabled** (`COMPASS_USE = 0`): heading comes from the overhead beacon, not the magnetometer next to the brushless motor.
* **Active IR Beacon Array:**
  * Mounted rigidly to the shock towers or roof cage (isolated from body-shell flex).
  * **Geometry:** 4 high-output $850\text{nm}$ IR LEDs (wide viewing angle, e.g., $120^\circ$ half-angle) arranged in an asymmetric "T" or kite pattern, with a fifth LED optional for redundancy. The asymmetry guarantees a unique solution for $0^\circ - 360^\circ$ heading in a single video frame. Keep every LED at least $0.15\text{m}$ from every other LED so they stay separate blobs at $25\text{m}$ AGL.
  * **Known geometry:** the LED positions are measured precisely and stored as the 3D model for PnP. The LED layout is the reference that replaces the rangefinder.
  * **Modulation (Optional Enhancement):** Blinking the LEDs at a known frequency synchronized with the camera shutter (or simple PWM dimming) can further reject solar clutter.

### 2.3 Communications & Telemetry Routing
* **MAVLink Routing:** `mavlink-router` runs on the UAV companion computer, bridging four distinct MAVLink endpoints using unique `SYSID`s:
  * `SYSID 1`: UAV Pixhawk (ArduCopter)
  * `SYSID 2`: UGV Pixhawk (ArduRover)
  * `SYSID 191`: UAV Companion Computer (Onboard Guidance/Vision)
  * `SYSID 255`: Ground Control Station (GCS)
* **GCS Link:** 5.8 GHz Wi-Fi from the Pi 5 carries MAVLink plus the bore RGB H.264 stream (RTP/UDP). 5.8 GHz keeps it off the 2.4 GHz RC control links.
* **Air-to-Ground Link:** Because the UAV and UGV are within line-of-sight ($15\text{m} - 150\text{m}$), a pair of $915\text{MHz}$ SiK telemetry radios (set to $115200\text{ baud}$, `OP_RESEND` disabled for low latency) or a custom ESP32-based ESP-NOW MAVLink bridge provides $20\text{Hz} - 50\text{Hz}$ command updates. Expected one-way latency is roughly $30\text{ms} - 100\text{ms}$ for SiK and lower for ESP-NOW. Measure it in Phase 1 and design the guidance loop for the measured value.

---

## 3. Coordinate Frames & Vision-to-Ground Math

The companion computer estimates the UGV pose $(N_{ugv}, E_{ugv}, \psi_{ugv})$ in the local North-East-Down ($NED$) frame from each bore IR frame.

### 3.1 Beacon Detection and Identification
1. Threshold the IR image (short exposure, bandpass filter) and find blob centroids $(u_i, v_i)$, sub-pixel.
2. Undistort the centroids using the calibrated intrinsics $K$ and distortion coefficients.
3. Identify which blob is which LED using the asymmetric geometry (e.g., the unique front LED of the kite).

### 3.2 Relative Pose via PnP
With the measured 3D LED positions $\mathbf{P}_i$ in the beacon frame and the identified image points, solve for the beacon pose relative to the camera:
$$\left(R_{beacon}^{cam},\ \mathbf{t}_{beacon}^{cam}\right) = \text{solvePnP}\left(\{\mathbf{P}_i\}, \{(u_i, v_i)\}, K\right)$$
using the IPPE solver (the LEDs are coplanar). This gives the beacon's position and orientation relative to the camera directly, including range, without any rangefinder.

Rotate into $NED$ using the fixed camera mount rotation $R_{cam}^{body}$ (from calibration) and the UAV attitude $R_{body}^{NED}(\phi, \theta, \psi_{uav})$ interpolated to the frame timestamp:
$$\mathbf{t}_{NED} = R_{body}^{NED} \cdot R_{cam}^{body} \cdot \mathbf{t}_{beacon}^{cam} = \begin{bmatrix} t_N \\ t_E \\ t_D \end{bmatrix}$$

### 3.3 Height Fusion (Baro + PnP)
PnP range is unbiased but noisy at altitude (with 0.3 px centroid noise, roughly $\pm 0.2\text{m}$ at $15\text{m}$ and $\pm 0.5\text{m}$ at $25\text{m}$ for a $60^\circ$ lens). Barometric altitude is smooth but drifts and doesn't know the terrain under the car. Fuse them in a simple complementary or 1D Kalman filter:
* State: $\hat{h}$, the UAV height above the beacon plane.
* Prediction: changes in baro relative altitude (high rate, low noise).
* Correction: $t_D$ from PnP (each frame, measurement noise scaled with $t_D^2$).

The filter tracks slow terrain changes and baro drift while rejecting single-frame PnP noise.

### 3.4 Ground Position
Re-scale the ray to the fused height to get the UGV position relative to the UAV:
$$\lambda = \frac{\hat{h}}{t_D}, \qquad N_{ugv} = N_{uav} + \lambda\, t_N, \qquad E_{ugv} = E_{uav} + \lambda\, t_E$$
Because $\hat{h}$ is height above the *beacon plane*, the beacon's mounting height on the car is already accounted for.

### 3.5 Heading ($\psi_{ugv}$)
Take the beacon's forward axis from $R_{beacon}^{cam}$, rotate it into $NED$ with the same chain, and project it onto the horizontal plane:
$$\psi_{ugv} = \operatorname{atan2}(f_E, f_N)$$
This is independent of height and immune to magnetic interference from the RC car's brushless motor.

### 3.6 Expected Accuracy
For the planned $60^\circ$ lens and $15\text{m} - 25\text{m}$ AGL, with the UGV kept within the inner 60% of the frame:
* Horizontal error from a $1\text{m}$ height error: about $0.35\text{m}$ at the edge of that region, near zero at center.
* Heading noise: about $1^\circ - 2^\circ$ per frame before filtering.
* Dominant remaining errors: attitude and timestamp mismatch (at $100^\circ/\text{s}$ of yaw, $20\text{ms}$ of skew is $2^\circ$) and UAV GPS drift for world-fixed paths (Scenario 1).

---

## 4. ArduRover Control Strategy (Non-GPS Guidance)

There are two primary ways to command the UGV Pixhawk over MAVLink without GPS. **Option A** is recommended for initial development; **Option B** is recommended for full autonomous path-following.

### Option A: Direct Visual Servoing (`SET_ATTITUDE_TARGET`) — *Recommended Phase 1*
* **How it works:** The UAV companion computer runs a Pure Pursuit controller. It calculates the desired heading $\psi_{des}$ to the next lookahead point on the path, computes the heading error $e_\psi = \psi_{des} - \psi_{ugv}$, and commands a target yaw rate $\dot{\psi}_{cmd} = K_p e_\psi$ and normalized thrust $T_{cmd} \in [0, 1]$ directly to ArduRover in `GUIDED` mode.
* **Pros:** Zero EKF tuning required on the UGV; ArduRover acts purely as a high-speed gyro-stabilized steering/throttle controller. Immune to EKF position divergence.
* **Cons:** If vision drops for $0.2\text{s}$, the car cannot dead-reckon along a curve on its own.

### Option B: Synthetic Vision Odometry (`VISION_POSITION_ESTIMATE`) — *Recommended Phase 2*
* **How it works:** The UAV companion computer streams the computed $(N_{ugv}, E_{ugv}, 0)$ and $\psi_{ugv}$ to the UGV Pixhawk at $20\text{Hz}$ via the MAVLink `VISION_POSITION_ESTIMATE` message. ArduRover's EKF3 is configured with `EK3_SRC1_POSXY = 6` (ExternalNav) and `EK3_SRC1_YAW = 6` (ExternalNav).
* **Pros:** ArduRover unlocks its full native autonomous stack—you can upload standard MAVLink `MISSION_ITEM_INT` waypoint files directly to the car, use ArduRover's built-in S-curve path planning, speed controllers, and dead-reckoning between camera frames.
* **Cons:** Requires careful time-synchronization (`TIMESYNC` MAVLink protocol) between the UAV companion computer and UGV Pixhawk so EKF3 doesn't reject delayed vision packets.

---

## 5. Phased Implementation Roadmap

1. **Phase 1 (Bench & Tethered Testing):** Configure ArduRover on the 1/8 RC car in `MANUAL` and `ACRO` modes. Verify `SET_ATTITUDE_TARGET` commands from a laptop over SiK radio and measure link latency. Build and test the 4-LED $850\text{nm}$ roof beacon and measure its LED positions for the PnP model.
2. **Phase 2 (Static Tripod / Elevated Mast Test):** Mount the bore IR and RGB USB cameras and the Pi 5 on a tall tripod or balcony ($5\text{m} - 10\text{m}$ high). Calibrate intrinsics and the IR-to-RGB extrinsics, measure camera latency, verify PnP position, range and heading against a surveyed grid, and run closed-loop Pure Pursuit driving in a parking lot/field.
3. **Phase 3 (Hovering UAV Integration):** Mount the camera plate and Pi 5 onto the Pixhawk quadcopter. Hover at $15\text{m} - 20\text{m}$ AGL, validate the baro + PnP height fusion, and execute **Scenario 1** (preprogrammed path) and **Scenario 2** (click-to-navigate on GCS).
4. **Phase 4 (Dynamic Overwatch & EKF3 Fusion):** Transition to `VISION_POSITION_ESTIMATE`, enable UAV active tracking (**Scenario 3**) for long-range off-road runs, and add the forward USB camera(s) for look-ahead hazard detection (**Scenario 4**).
