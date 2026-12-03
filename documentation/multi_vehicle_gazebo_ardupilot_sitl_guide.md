# Simulation Architecture & Setup: Multi-Vehicle ArduPilot SITL + Gazebo

> **Status against the repository.** This guide is the original simulation plan. The implementation in `sim/` differs: there is no LiDAR or rangefinder (height comes from barometer and PnP), there is no Pure Pursuit controller yet (the car is driven by RC override), and MAVLink runs over SITL TCP ports 5760/5762 (copter) and 5770 (rover), not UDP 14550/14551/14560/14561. Acceptance lines are set in `sim/eval/`, not by the criteria in section 8. The car's actuator gains in section 4.1 are carried into `sim/models/evadersim_car/model.sdf` as untuned starting values.

## 1. Simulation Objectives
Before risking physical hardware on an off-road course, we can validate the entire software stack—vision detection, ray-plane projection, MAVLink routing, and ArduRover guidance—inside a physics-based **Gazebo (Harmonic/Garden) + ArduPilot SITL (Software-In-The-Loop)** environment.

### What the Simulation Validates:
1. **Multi-Instance MAVLink Routing:** Verifying `SYSID` separation between the UAV (`SYSID 1`), UGV (`SYSID 2`), Companion Script (`SYSID 191`), and GCS (`SYSID 255`).
2. **Coordinate Transformation Math:** Testing the pinhole camera projection and UAV attitude compensation (`ATTITUDE` + `RANGEFINDER` fusion) in real time without needing a physical drone in the air.
3. **Non-GPS ArduRover Control:** Tuning Pure Pursuit gains (`SET_ATTITUDE_TARGET`) or validating EKF3 `ExternalNav` (`VISION_POSITION_ESTIMATE`) parameter setups on simulated dirt/terrain.
4. **Failsafe Behavior:** Simulating camera occlusion, tracking dropouts, and MAVLink link losses.

---

## 2. Simulation Stack & Closed-Loop Actuator Architecture
Both ArduPilot SITL instances run in lockstep with Gazebo via the **`ArduPilotPlugin`** (`libArduPilotPlugin.so`) using the JSON UDP protocol. For every physics step, Gazebo sends simulated IMU/gyro/accel states to SITL, and SITL returns normalized PWM servo outputs ($1000\mu\text{s} - 2000\mu\text{s}$) that Gazebo maps directly to physical joint velocities and positions.

```
+-----------------------------------------------------------------------------------+
|                                  GAZEBO WORLD                                     |
|                                                                                   |
|   [ Iris Quadcopter Model ]                          [ 1/8 Scale Rover Model ]    |
|    - Downward Camera & 1D LiDAR                       - Roof Asymmetric Markers   |
|    - ArduPilotPlugin (UDP 9002)                       - ArduPilotPlugin (9012)    |
|       * Out: Rotor 1-4 Angular Vel.                      * Out Ch1: Steer Hinge   |
|       * In:  IMU (Gyro/Accel/Mag)                        * Out Ch3: Wheel Torque  |
|                                                          * In:  Rover IMU State   |
+--------------|----------------------^-------------------------------^-------------+
               | gz-transport         | JSON/PWM (UDP 9002)           | JSON/PWM (UDP 9012)
               v                      v                               v
+---------------------------------+  +-----------------------+  +-------------------+
|   ROS 2 / Python Vision Node    |  | ArduCopter SITL (I=0) |  | ArduRover SITL (1)|
|  (Simulates Companion Computer) |  | - SYSID_THISMAV = 1   |  | - SYSID_THISMAV=2 |
|  - Detects Roof Beacon Pattern  |  | - UDP 14550 (GCS)     |  | - UDP 14561 (Comp)|
|  - Computes NED Pose & Heading  |  | - UDP 14551 (Comp)    |  | - GPS Disabled    |
+--------------|------------------+  +-----------------------+  +-------------------+
               |                                ^                         ^
               +--- MAVLink (ATTITUDE / LiDAR) -+                         |
               +--- MAVLink (SET_ATTITUDE_TARGET / VISION_POS) -----------+
```

---

## 3. Environment Prerequisites
* **OS:** Ubuntu 22.04 LTS or 24.04 LTS (native or WSL2 with WSLg for GPU-accelerated Gazebo rendering).
* **Gazebo:** Gazebo Harmonic (recommended for modern ArduPilot `ardupilot_gazebo` plugin).
* **ArduPilot:** Cloned and built from source (`ArduCopter` and `Rover` targets) alongside `ardupilot_gazebo`.
* **Middleware:** Python 3 (`opencv-python`, `numpy`, `pymavlink`, `gz-transport13` Python bindings) or ROS 2 Jazzy/Humble with `ros_gz_bridge`.

---

## 4. World, Sensor & Actuator Plugin Configurations

### 4.1 UGV Model: Emissive Roof Beacon & Ackermann Actuator Routing
A 1/8 scale off-road RC car uses **Ackermann steering** (front wheel steer hinges + rear/4WD wheel drive). Inside the UGV's `.sdf` file, you must:
1. Mount the 4 emissive markers rigidly to the chassis roof (`<emissive>1 0 0 1</emissive>`) to replicate an $850\text{nm}$ bandpass-filtered camera view.
2. Configure `ArduPilotPlugin` on UDP port `9012` to map **Channel 1 (Steering)** to the front steering knuckle joints (`POSITION` control in radians) and **Channel 3 (Throttle)** to the drive wheel joints (`VELOCITY` control in $\text{rad/s}$).

```xml
<!-- 1. Asymmetric Roof Beacon (Mimics 850nm IR LEDs) -->
<link name="ir_beacon_link">
  <pose>0 0 0.18 0 0 0</pose>
  <visual name="led_front">
    <pose>0.18 0 0 0 0 0</pose>
    <geometry><sphere><radius>0.015</radius></sphere></geometry>
    <material><emissive>1 0 0 1</emissive></material>
  </visual>
  <visual name="led_rear_left">
    <pose>-0.15 0.10 0 0 0 0</pose>
    <geometry><sphere><radius>0.015</radius></sphere></geometry>
    <material><emissive>1 0 0 1</emissive></material>
  </visual>
  <visual name="led_rear_right">
    <pose>-0.15 -0.10 0 0 0 0</pose>
    <geometry><sphere><radius>0.015</radius></sphere></geometry>
    <material><emissive>1 0 0 1</emissive></material>
  </visual>
  <visual name="led_center">
    <pose>-0.03 0 0 0 0 0</pose>
    <geometry><sphere><radius>0.015</radius></sphere></geometry>
    <material><emissive>1 0 0 1</emissive></material>
  </visual>
</link>

<!-- 2. Bidirectional SITL-to-Gazebo Actuator & IMU Plugin (UGV) -->
<plugin filename="ArduPilotPlugin" name="ardupilot_gazebo::ArduPilotPlugin">
  <fdm_addr>127.0.0.1</fdm_addr>
  <fdm_port_in>9012</fdm_port_in>
  <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>
  <lock_step>1</lock_step>
  <modelXYZToAirplaneXForwardZDown>0 0 0 3.141593 0 0</modelXYZToAirplaneXForwardZDown>
  <gazeboXYZToNED>0 0 0 3.141593 0 1.57079632</gazeboXYZToNED>
  <imuName>ugv_imu_link::imu_sensor</imuName>

  <!-- Channel 1 (Servo 1): Front Steering Hinges (-0.52 rad to +0.52 rad / +-30 deg) -->
  <control channel="0">
    <jointName>front_left_steering_joint</jointName>
    <useForce>1</useForce>
    <multiplier>-1.04</multiplier>
    <offset>-0.5</offset>
    <servo_min>1000</servo_min>
    <servo_max>2000</servo_max>
    <type>POSITION</type>
    <p_gain>20.0</p_gain>
    <i_gain>0.0</i_gain>
    <d_gain>0.5</d_gain>
  </control>
  <control channel="0">
    <jointName>front_right_steering_joint</jointName>
    <useForce>1</useForce>
    <multiplier>-1.04</multiplier>
    <offset>-0.5</offset>
    <servo_min>1000</servo_min>
    <servo_max>2000</servo_max>
    <type>POSITION</type>
    <p_gain>20.0</p_gain>
    <i_gain>0.0</i_gain>
    <d_gain>0.5</d_gain>
  </control>

  <!-- Channel 3 (Servo 3): Drive Wheels (Bidirectional Throttle: -50 to +50 rad/s) -->
  <control channel="2">
    <jointName>rear_left_wheel_joint</jointName>
    <useForce>1</useForce>
    <multiplier>100.0</multiplier>
    <offset>-0.5</offset>
    <servo_min>1000</servo_min>
    <servo_max>2000</servo_max>
    <type>VELOCITY</type>
    <p_gain>2.0</p_gain>
    <i_gain>0.1</i_gain>
    <d_gain>0.0</d_gain>
  </control>
  <control channel="2">
    <jointName>rear_right_wheel_joint</jointName>
    <useForce>1</useForce>
    <multiplier>100.0</multiplier>
    <offset>-0.5</offset>
    <servo_min>1000</servo_min>
    <servo_max>2000</servo_max>
    <type>VELOCITY</type>
    <p_gain>2.0</p_gain>
    <i_gain>0.1</i_gain>
    <d_gain>0.0</d_gain>
  </control>
</plugin>
```
*(Note: In ArduPilot's `ArduPilotPlugin`, `<control channel="0">` corresponds to `SERVO1_FUNCTION` (GroundSteering = `26`), and `<control channel="2">` corresponds to `SERVO3_FUNCTION` (Throttle = `70`). With `<offset>-0.5</offset>`, a neutral $1500\mu\text{s}$ PWM signal produces $(0.5 - 0.5) \times \text{multiplier} = 0$, giving centered steering and zero wheel velocity.)*

### 4.2 UAV Model: Downward Sensors & Rotor Actuator Routing
The quadcopter (`iris_with_ardupilot`) uses its standard `ArduPilotPlugin` instance bound to **`<fdm_port_in>9002</fdm_port_in>`**, mapping Channels `0–3` (`SERVO1`–`SERVO4`) to the 4 rotor joints (`VELOCITY` control up to $838\text{ rad/s}$). 

Attach two downward-facing sensors (`<pose>0 0 -0.05 0 1.5708 0</pose>`) to the quadcopter's base link:
1. **Downward Camera (`camera`):**
   * Resolution: $1280 \times 720$ at $30\text{Hz}$.
   * Horizontal FoV: $1.396\text{ rad}$ ($80^\circ$) — yields focal length $f_x = \frac{1280}{2 \tan(40^\circ)} \approx 762.7\text{ px}$.
2. **Downward 1D LiDAR (`gpu_lidar`):**
   * Single ray pointing straight down ($-Z$ body axis), publishing `AGL` distance at $50\text{Hz}$.

---

## 5. Launching Multi-Vehicle ArduPilot SITL
Run two separate `sim_vehicle.py` instances using the `-I` (instance) flag. By default, `sim_vehicle.py` calculates the JSON/FDM port as $9002 + (10 \times I)$, so **Instance 0** automatically connects to Gazebo port `9002` (UAV) and **Instance 1** automatically connects to Gazebo port `9012` (UGV).

### Terminal 1: Launch Gazebo World
```bash
gz sim -v4 -r air_ground_coop.sdf
```

### Terminal 2: Launch UAV SITL (Instance 0 — ArduCopter $\leftrightarrow$ Port 9002)
```bash
cd ~/ardupilot/ArduCopter
../Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
  -I 0 --sysid 1 \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551
```
* `14550`: Connects to Mission Planner / QGroundControl.
* `14551`: Connects to your Python Companion Script to read UAV `ATTITUDE` and `RANGEFINDER` altitude.

### Terminal 3: Launch UGV SITL (Instance 1 — ArduRover $\leftrightarrow$ Port 9012)
```bash
cd ~/ardupilot/Rover
../Tools/autotest/sim_vehicle.py -v Rover -f gazebo-rover --model JSON \
  -I 1 --sysid 2 \
  --add-param-file=ugv_nogps.parm \
  --out=udp:127.0.0.1:14560 \
  --out=udp:127.0.0.1:14561
```
* `14561`: Connects to your Python Companion Script to receive `SET_ATTITUDE_TARGET` or `VISION_POSITION_ESTIMATE` commands.

---

## 6. Critical ArduRover SITL Parameters (`ugv_nogps.parm`)
To ensure ArduRover outputs steering/throttle PWMs to Gazebo without a GPS lock, load these parameters into Instance 1:

```ini
# Identify as Vehicle 2
SYSID_THISMAV 2

# Ensure PWM outputs map to the Gazebo ArduPilotPlugin channels (0 and 2)
SERVO1_FUNCTION 26   # GroundSteering
SERVO3_FUNCTION 70   # Throttle
SERVO3_MIN 1000
SERVO3_TRIM 1500     # Center trim for bidirectional reverse/forward in Gazebo
SERVO3_MAX 2000

# Disable Simulated GPS completely
GPS_TYPE 0
SIM_GPS_DISABLE 1

# Disable Compass (immune to motor EMI; yaw comes from overhead IR constellation)
COMPASS_USE 0
COMPASS_USE2 0
COMPASS_USE3 0

# Option A: Allow GUIDED mode without GPS/Position Lock (for SET_ATTITUDE_TARGET)
ARMING_CHECK 0
EK3_SRC1_POSXY 0
EK3_SRC1_VELXY 0
EK3_SRC1_YAW 0

# Option B: Uncomment below if testing EKF3 ExternalNav (VISION_POSITION_ESTIMATE)
# EK3_SRC1_POSXY 6
# EK3_SRC1_VELXY 0
# EK3_SRC1_POSZ 0
# EK3_SRC1_YAW 6
```

---

## 7. Companion Computer Sim Script Pipeline (`companion_sim.py`)
Your Python script acts identically to the real Raspberry Pi / Jetson onboard the drone, simply swapping hardware camera/UART interfaces for simulation sockets:
1. **Image & LiDAR Acquisition:** Subscribes to Gazebo's downward camera and 1D LiDAR topics via `gz.transport13`.
2. **Blob Detection & Pose Extraction:**
   * Thresholds the red/emissive channel (`cv2.inRange`) to isolate the 4 roof markers.
   * Finds contours and centroids $(u_i, v_i)$ for $i \in \{1..4\}$ and solves the asymmetric kite geometry to get pixel center $(u_c, v_c)$ and heading vector.
3. **3D Projection:** Queries the latest UAV quaternion from `udp:127.0.0.1:14551` and LiDAR `AGL` height, projecting $(u_c, v_c)$ into local $NED$ meters $(N_{ugv}, E_{ugv})$ and world heading $\psi_{ugv}$.
4. **Guidance Loop ($20\text{Hz}$):**
   * Computes Pure Pursuit steering/yaw-rate toward the active waypoint list.
   * Packs and sends `mavutil.mavlink.MAVLink_set_attitude_target_message` to `udp:127.0.0.1:14561` (`target_system=2`).

---

## 8. Recommended Simulation Test Matrix
Run these four progressive tests in Gazebo before moving to hardware sizing and bench builds:

| Test # | Test Name | Setup | Pass Criteria |
| :--- | :--- | :--- | :--- |
| **SIM-1** | **Static Projection Calibration** | Hover UAV at $15\text{m}$ AGL. Place stationary UGV at known $(N, E)$ coordinates and headings ($0^\circ, 90^\circ, 180^\circ, 270^\circ$). | Projected UGV position error $< 0.15\text{m}$; heading error $< 3^\circ$. |
| **SIM-2** | **Pitch/Roll Compensation** | Command UAV to pitch/roll dynamically ($\pm 15^\circ$) while hovering over stationary UGV. | Estimated UGV ground position remains stationary (verifies $R_{body}^{NED}$ rotation math). |
| **SIM-3** | **Closed-Loop Figure-8** | Hover UAV at $20\text{m}$ AGL. Execute Pure Pursuit figure-8 path on UGV at $3\text{m/s}$. | UGV tracks path smoothly with $< 0.5\text{m}$ cross-track error and zero oscillations. |
| **SIM-4** | **Tracking Loss Failsafe** | Spawn a visual occluder (tree/roof) between UAV and UGV mid-run. | UGV transitions to `HOLD` (stops moving) within $0.5\text{s}$ of marker occlusion. |