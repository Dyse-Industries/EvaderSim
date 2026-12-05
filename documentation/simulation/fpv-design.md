# FPV views (fpv)

![Date Badge](https://img.shields.io/badge/Date-December_4,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

Related: [`rc-operator-input-design.md`](rc-operator-input-design.md) (browser console and RC), [`quad-plant-design.md`](quad-plant-design.md) §5.1 (pursuit lean envelope), [`../perception/research/camera-dejitter.json`](../perception/research/camera-dejitter.json) (stabilization building blocks), [`../../ros/src/evader_operator/README.md`](../../ros/src/evader_operator/README.md) (package).

---

### 1. Introduction

The operator needs a live downward view that stays on the car while the quad leans and translates in pursuit. Raw bore RGB shows platform tilt and chase lag; the FPV node turns that into two driver streams: a nadir-centred bore crop and a forward+down mux, both with a vehicle-state HUD.

This design is the FPV image path only: inputs, stabilize stages, outputs, HUD, and how the page consumes the streams. RC sticks, arming, Gazebo pause, and beacon estimation are out of scope. FPV never warps frames into `beacon_detector`.

Scenarios:

- **Watch the car from above**: the driver view stays on the beacon while the companion flies Follow. Failure: the car drifts out of the crop, or lean makes the ground swim while the CoM mark stays centred.
- **Mux context**: the operator sees forward RGB above the stabilized down view to judge heading and obstacles. Failure: wrong stack order, missing forward half, or a seam that cuts the useful down crop.
- **HUD awareness**: armed/mode/battery for both vehicles is readable on the FPV frame without leaving the driver view. Failure: stale or blank status when the bridge is up.
- **Miss and recover**: LEDs drop for a short time (glare, FOV edge); the crop coasts then returns when LEDs reappear. Failure: hard snap to full frame every miss, or a stuck crop after the hold window.

---

### 2. Requirements

1. **Two driver streams.** The system publishes a bore-only FPV image and a forward+down mux image as ROS `sensor_msgs/Image` (rgb8), consumable by the operator console MJPEG path.
2. **Beacon-centred crop.** When bright LED blobs are visible in the downward RGB frame, the bore (and mux down half) keep their area-weighted centre near the image centre via a large padded crop.
3. **Translation lead.** The zoom centre uses relative horizontal velocity `v_car − v_quad` in the nadir image plane so the crop leads like the follow law and coasts through short LED misses.
4. **Attitude derotation.** Before LED detection and crop, the downward frame is derotated from measured camera attitude toward a nadir (or optionally smoothed) reference so roll/pitch lean does not rotate the ground under the crop.
5. **Display only.** Stabilization applies only to FPV outputs. Estimation cameras and topics are unchanged.
6. **HUD.** Each published FPV frame carries timestamp/machine id, pause flag, and per-vehicle arm/mode/voltage/battery when the operator bridge status URL is reachable.
7. **Same binary in sim and field.** The FPV node runs in `evader_operator` on the companion (`config:=sim|field`), with topic and status URL parameters.
8. **Survive bad frames.** A decode, warp, or crop failure logs and skips that frame; the node keeps spinning.

---

### 3. Technical Overview

`ros2 run evader_operator fpv` is a ROS 2 node. It subscribes to bore RGB, forward RGB, quad odometry (pose + twist), and car odometry; polls the operator bridge `/status.json` on a timer; and publishes `/uav/fpv/bore_rgb` and `/uav/fpv/mux_rgb`. The console `camera.py` maps those topics to `fpv_bore` and `fpv_mux` MJPEG for the driver view.

Pure image and filter math lives in `stabilize.py` (and a host mirror of the zoom filter in `evader_py.guidance.zoom` for bag analysis). HUD text is `fpv_hud.py`. Drawing is `annotate.py`.

```mermaid
flowchart LR
  BRGB["/uav/bore_rgb/image_raw"] --> FPV[fpv node]
  FRGB["/uav/fwd_rgb/image_raw"] --> FPV
  QO["/uav/mavros/local_position/odom"] --> FPV
  CO["/ugv/odom"] --> FPV
  ST["bridge /status.json"] --> FPV
  FPV --> BORE["/uav/fpv/bore_rgb"]
  FPV --> MUX["/uav/fpv/mux_rgb"]
  BORE --> PAGE[camera.py MJPEG]
  MUX --> PAGE
```

Per downward frame:

```mermaid
flowchart TD
  IN[decode bore RGB] --> ATT[attitude warp]
  ATT --> LED[LED CoM]
  QO2[quad odom attitude + twist] --> ATT
  QO2 --> RATE[image rate from v_rel]
  CO2[car odom twist] --> RATE
  LED --> ZOOM[ZoomCenter EMA + lead]
  RATE --> ZOOM
  ZOOM --> CROP[center_crop]
  CROP --> BORE2[annotate + publish bore]
  CROP --> STACK[stack with forward]
  STACK --> MUX2[annotate + publish mux]
```

---

### 4. Architecture

Package: `ros/src/evader_operator`. Entry point: `fpv` → `evader_operator.fpv:main`. Sibling: operator bridge (`rc-operator-input-design.md`). Upstream cameras come from the sim clock-bridge or field drivers on the topics below.

#### 4.1 Topics and parameters

| Direction | Default topic | Role |
| :--- | :--- | :--- |
| in | `/uav/bore_rgb/image_raw` | Downward RGB source |
| in | `/uav/fwd_rgb/image_raw` | Forward RGB for mux |
| in | `/uav/mavros/local_position/odom` | Quad ENU pose, attitude, horizontal twist |
| in | `/ugv/odom` | Car ENU pose and twist (filter or truth-equivalent in analysis) |
| out | `/uav/fpv/bore_rgb` | Stabilized bore + HUD |
| out | `/uav/fpv/mux_rgb` | Forward (trimmed) above stabilized bore + HUD |

Parameters (ROS, with the same names as today's node unless noted):

| Parameter | Default | Role |
| :--- | ---: | :--- |
| `crop_frac` | 0.75 | Fraction of the source kept in the CoM crop window |
| `led_threshold` / `led_min_area` | 220 / 4 | LED blob gate on the (warped) gray image |
| `zoom_alpha` / `zoom_hold_s` / `zoom_lead_s` | 0.12 / 2.5 / 0.25 | EMA, miss hold, relative-velocity lead |
| `hfov_deg` | 60.0 | Pinhole fx/fy for rate projection and attitude warp |
| `forward_trim_bottom_frac` | 0.0 | Bottom of forward image discarded before stack (0 keeps full forward; seam line still drawn) |
| `sigma` | 0.8 | Gaussian blur after stabilize (0 disables) |
| `status_url` / `status_period` | `http://127.0.0.1:8090/status.json` / 0.5 | HUD poll |
| `attitude_stabilize` | true | Enable §4.3 warp |
| `attitude_ref` | `nadir` | `nadir` or `smooth` |
| `attitude_clamp_deg` | 15.0 | Max \|roll\|/\|pitch\| correction |
| `attitude_alpha` | 0.15 | Spherical EMA gain when `attitude_ref=smooth` |

Mount: body-fixed downward camera, same convention as `image_rate_from_rel_enu` (optical axis toward the ground). Intrinsics are square-pixel pinhole from `hfov_deg` and image width until a `camera_info` subscription is added.

#### 4.2 Bore pipeline ownership

One downward `Image` callback owns the frame. Latest forward image and odometry are held under ordinary node concurrency (odom callbacks update `OdomRates`; forward callback replaces the held forward message). No separate worker thread. Publish both outputs from the downward callback so bore and mux share the same stabilized down crop and stamp.

Order is fixed: **attitude warp → LED CoM → ZoomCenter → center_crop → smooth → annotate**. Detecting LEDs after derotation keeps the CoM in the levelled image.

#### 4.3 Attitude derotation

Serves: requirement 4.

Measured camera attitude \(R_{\mathrm{cam}}^{\mathrm{world}}\) comes from the quad odometry quaternion composed with the fixed bore mount. Reference attitude \(R_{\mathrm{ref}}^{\mathrm{world}}\):

- **`nadir`**: world roll = pitch = 0, yaw = measured yaw (ground level, heading follows the quad).
- **`smooth`**: spherical EMA of recent \(R_{\mathrm{cam}}\) (high-frequency jitter only).

Correction:

$$
R_{\mathrm{corr}} = \bigl(R_{\mathrm{ref}}^{\mathrm{world}}\bigr)^{\!\top}\, R_{\mathrm{cam}}^{\mathrm{world}}.
$$

Clamp the roll/pitch part of \(R_{\mathrm{corr}}\) to `attitude_clamp_deg` so a bad sample cannot empty the frame. Warp with the pinhole rotation map

$$
\tilde{\mathbf{u}}' \sim K\, R_{\mathrm{corr}}\, K^{-1}\, \tilde{\mathbf{u}},
$$

via `cv2.warpPerspective` (black borders). Identity / disabled path returns the input image unchanged.

Stamp policy: use the latest odom sample on the downward callback. Documented lag until image–IMU time sync is wired. Optional later: gyro or finite-difference lead on \(R_{\mathrm{corr}}\) analogous to `zoom_lead_s`.

Public helpers in `stabilize.py` (signatures):

```python
def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray: ...
def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray: ...
def correction_R(
    R_cam: np.ndarray,
    *,
    ref: str,
    R_smooth: np.ndarray | None,
    clamp_rad: float,
) -> tuple[np.ndarray, np.ndarray | None]: ...
def attitude_warp(
    img: np.ndarray,
    R_corr: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> np.ndarray: ...
```

`OdomRates` (or successor) keeps the full orientation quaternion, not yaw alone, for both the warp and the existing yaw used in `image_rate_from_rel_enu`.

#### 4.4 Translation zoom

Serves: requirements 2–3.

Unchanged algorithm in `stabilize.py` / `evader_py.guidance.zoom`:

- `led_com`: threshold, connected components, area-weighted centroid.
- `image_rate_from_rel_enu`: body-forward/left from ENU `v_rel` and yaw; `du,dv = (−fx/h)·v_left`, `(−fy/h)·v_fwd`; rate clamp.
- `ZoomCenter`: EMA on measurement; integrate rate while missing within `hold_s`; return centre advanced by `lead_s * rate`.
- `center_crop`: window `crop_frac` of the frame about the centre, pad outside the source, resize to full resolution.

Host analysis replays CoM + zoom against truth-projected LED CoM (`analyze_replay.replay_fpv_zoom`). Attitude warp replay is optional and needs attitude in the bag or truth (§8).

#### 4.5 Mux

Serves: requirement 1 (mux stream).

`stack_views`: resize forward to down size, optionally drop the bottom `forward_trim_bottom_frac` (default 0 keeps the full forward frame), stack above the stabilized down image. Annotate with `seam_y` at the join (yellow line). If no forward frame has arrived yet, publish the stabilized down image alone as mux content (seam omitted).

#### 4.6 HUD and annotate

Serves: requirement 6.

`fpv_hud.fetch_status` / `hud_from_status`: UTC stamp + hostname; `PAUSED` when set; for `quad` and `car`, arm/mode/voltage and battery fraction bars. `annotate` draws label, lines, batteries, optional CoM mark at the output centre, and mux seam. Status poll period is `status_period`; a failed fetch keeps the last HUD or the waiting line.

#### 4.7 Page consumption

`camera.DRIVER_CAMERAS` binds `fpv_bore` → `/uav/fpv/bore_rgb` and `fpv_mux` → `/uav/fpv/mux_rgb`. Raw cameras remain separate optional windows. JPEG quality stays in `camera.py`; FPV does not re-encode for the page.

#### 4.8 Error handling

- Unknown image encoding: decode path treats empty/3-byte step as RGB; mono promotes to 3-channel for LED/annotate.
- Non-finite zoom centre or rate: crop falls back to the full frame or zero rate (existing guards).
- Attitude sample missing: skip warp (identity) until the first odom.
- Exception in `_publish`: log, do not kill the node.

#### 4.9 Dependencies

No new third-party packages. Uses existing OpenCV (via `opencv-python-headless` on the companion image), NumPy, rclpy, `sensor_msgs`, `nav_msgs`.

---

### 5. Alternatives

| Alternative | Why not chosen |
| :--- | :--- |
| Feature / optical-flow DIS | Sparse LED scene and IR-lit RGB are weak on texture; IMU rotation is available from odom [1], [2]. |
| Mechanical gimbal / soft mount | Operator display fix only; airframe change is separate and heavier [3]. |
| Warp IR into `beacon_detector` | Changes estimator geometry and timing; out of scope (requirement 5). |
| Full ground-plane homography from pose | Needs accurate range/plane and couples translation into the warp; translation is already handled by CoM + `v_rel`. |
| Smooth-only reference as default | Nadir lock matches “look at the car from above”; smooth kept as `attitude_ref=smooth` if clamp crops too hard [1]. |

---

### 6. Verification

- **Unit — LED / crop / zoom:** existing `test_stabilize` (CoM, padded crop, EMA, hold, lead, relative rate polarity).
- **Unit — attitude warp:** identity `R_corr` is a no-op; a pure roll/pitch of a synthetic axis-aligned grid returns toward axis-aligned within a pixel tolerance; clamp limits applied angle.
- **Unit — HUD:** existing `test_fpv_hud` for stamp and status lines.
- **Node smoke (sim):** with companion up, `/uav/fpv/bore_rgb` and `/uav/fpv/mux_rgb` publish; driver view selects them.
- **Operator check (sim follow):** lean the quad; ground stays level with `attitude_stabilize` on; CoM mark tracks the car; short LED occlusion coasts then recovers.
- **Negative:** `attitude_stabilize:=false` restores pre-warp behaviour (translation-only).

No pixel or degree pass bound is set here. Pursuit lean magnitudes for stress context are in `quad-plant-design.md` §5.1.

---

### 7. Performance

Bore RGB is 30 Hz class in sim. One `warpPerspective`, one connected-components pass, one resize crop, optional Gaussian blur, two annotates, two publishes per down frame. Cost is dominated by warp + annotate; not budgeted beyond “keep up with the camera” on the Pi 5. Measure frame age on the field image if the page feels late.

---

### 8. Risks and open questions

- **Stamp lag.** Odom and image clocks may disagree; a large lag makes the warp add shake. Until sync exists, latest-odom is documented behaviour.
- **`camera_info`.** Design uses HFOV parameter; calibrated \(K\) from `/uav/bore_rgb/camera_info` is better when the topic is trusted in both sim and field.
- **Field mounts.** `config/mounts/field.yaml` is unmeasured; wrong mount misaligns \(R_{\mathrm{cam}}\).
- **Analysis replay of attitude.** Bags may omit bore RGB; CoM replay uses oracle image CoM today. Attitude-stabilized replay needs attitude history.
- **Mux without forward.** Acceptable interim; page should still show a usable down view.
- **Clamp vs FOV.** At large lean, nadir lock + crop can black-border heavily; operators may switch to `smooth` or lower `crop_frac`.

---

### 9. Development plan

| Phase | Delivers | Status |
| :--- | :--- | :--- |
| 1. Translation FPV | LED CoM, ZoomCenter + `v_rel` lead, crop, mux, HUD, ROS topics, page wiring | Complete (tree as of 2026-12-04) |
| 2. Attitude warp | `attitude_warp` helpers, odom full orientation, parameters, unit tests | Planned |
| 3. Sim operator check | Follow lean session; on/off compare; document lag | Planned |
| 4. Analysis (optional) | Replay attitude stage when bags carry orientation | Planned |
| 5. `camera_info` + mount | Calibrated \(K\) and field mount composition | Planned |

---

### 10. Revision History

| Revision | Date | Author | Description |
| :--- | :--- | :--- | :--- |
| 1.0 | December 4, 2026 | Claude Opus 4.5 | Full FPV design: current translation path plus planned IMU/kinematic attitude derotation. |

---

## References

[1] C. D. Rodin, F. A. de Alcantara Andrade, A. R. Hovenburg, and T. A. Johansen, "A Survey of Practical Design Considerations of Optical Imaging Stabilization Systems for Small Unmanned Aerial Systems," *Sensors*, vol. 19, no. 22, p. 5022, 2019, doi: 10.3390/s19225022.

[2] RidgeRun, "Video Stabilization Process using IMU," *RidgeRun Video Stabilization Library*. [Online]. Available: https://developer.ridgerun.com/wiki/index.php/RidgeRun_Video_Stabilization_Library/Basics_and_Foundation/Video_Stabilization_Process_using_IMU. Accessed: Dec. 5, 2026.

[3] Z. Caratao et al., "MicaSense Aerial Pointing and Stabilization System: Dampening In-Flight Vibrations for Improved Agricultural Imaging," in *2018 AIAA Information Systems-AIAA Infotech @ Aerospace*, Kissimmee, FL, USA, 2018, doi: 10.2514/6.2018-1239.

[4] P. Lemaire, C. F. Crispim-Junior, L. Robinault, and L. Tougne, "Registering Unmanned Aerial Vehicle Videos in the Long Term," *Sensors*, vol. 21, no. 2, p. 513, 2021, doi: 10.3390/s21020513.
