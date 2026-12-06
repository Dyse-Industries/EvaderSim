# EKF measurement model (ekf-measurement-model)

![Date Badge](https://img.shields.io/badge/Date-December_3,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

---

### 1. Introduction

- The car's position and heading come from the drone's infrared camera. This component is the measurement that correction applies.
- Scope is that measurement and its covariance. The car motion model and the filter integration are separate.
- Scenarios still to be written as prose:
  - **Preprogrammed path**: the bore camera holds the beacon along a planned route.
  - **Follow**: the quad leans, the car sits off nadir, and the forward camera may see the car. The extrinsics come from the quad plant's reported pose (`../simulation/quad-plant-design.md`).
- **Follow failure (uncompensated pursuit tilt).** Commanded lean moves the image by order \(f\tan\theta\). When inter-frame image motion exceeds `gate_px`, association fails, the filter coasts, `lost_after_s` expires, and a detector pose fix restarts the lock. The estimate then jumps; the follow law chatters. SITL bag `2026-12-04_19-27-34` is the demonstration (unscored): tilt p95 ≈ 8.5°, max ≈ 17.3°; inter-frame centroid jump median ≈ 9 px with 81% of jumps above a 5 px gate.

---

### 2. Requirements

- This document assigns no requirement identifiers.
- Behavior is in §4. A later revision can assign identifiers; until then nothing here is traced.

---

### 3. Technical Overview

- Lives in `evader_py.estimation.measurement` (the `evader-py` package). `ugv_estimator` in `evader_estimation` calls it on each pixel update after placing the beacon observation with the camera pose at the capture stamp.
- Reads the beacon observation and that camera pose. Does not read truth state, scenario identifiers, or fault flags.
- Camera geometry and the noise budget are in `camera-localization-sizing.md`. Layout, missed LEDs, and false blobs are exercised in `../perception/led-layout-optimization.ipynb`. Neither supplies identifiers to inherit.
- Pieces: association of blobs to LEDs, pinhole prediction, and innovation covariance. `pose_correction` is unused until a separation bound exists.

---

### 4. Architecture

- Module `evader_py.estimation.measurement`. Upstream geometry is `camera-localization-sizing.md`. Upstream layout cases are `../perception/led-layout-optimization.ipynb`.

#### 4.1 Associated image points

```python
def predict_pixels(
    car_pose: CarPose,
    layout_m: Sequence[Vec3],
    camera_pose: RigidTransform,
    intrinsics: Intrinsics,
) -> list[Pixel]: ...


def associate(
    predicted: Sequence[Pixel],
    centroids_px: Sequence[Pixel],
    led_ids: Sequence[int],
) -> list[AssociatedPoint]: ...
```

- Evaluated when the camera pose at the capture stamp exists. The image and that pose are not retained.
- One evaluation at a time on the estimator thread. The detector stays stateless per frame.
- Prediction is the calibrated pinhole [1]: intrinsics, camera rotation and translation, and radial and tangential distortion.
- The observation is \(y = h(x, e, f) + v\) [2]. The car pose is \(x\). The LED positions in the car frame are \(e\). Intrinsics, distortion, and the camera pose at the stamp are \(f\).
- The bore camera and the forward camera share this prediction. The forward camera changes the extrinsics and the slant range.

#### 4.2 Innovation covariance

```python
def pixel_measurement(...) -> PixelUpdate | NoMeasurement:
    ...
```

- Bring-up \(R\) uses detector centroid \(\sigma_c\) only (`assumed` 0.3 px from the sizing note). Treating camera-pose image motion as if it were that noise overstates information and understates the gate need under lean.
- For a near-nadir target, body tilt \(\theta\) shifts the image by about \(f\tan\theta\). How that motion enters \(R\) or association is open (§8); it is not a required third noise row here.
- A predicted LED with no centroid is not a row of the update. A covariance per LED and intrinsic uncertainty are not added.
- The pose measurement has one 6×6 covariance. It is additive white Gaussian noise on the translation and the Rodrigues vector.
- Range variance \(\sigma_Z = Z^2 \sigma_c / (f \rho_{rms})\) from the sizing note is the variance of a range output. It is not a row of either covariance.
- Working precision is float64, the precision the companion estimator already uses.

#### 4.3 Pose correction

- `pose_correction` is unused. A separation bound for the two planar solutions is unset (§8). Pixel association of §4.1 is the correction the filter runs.

#### 4.4 Error handling

```python
class NoMeasurement(Enum):
    NO_ASSOCIATION = auto()
    CAMERA_POSE_UNAVAILABLE = auto()
```

- No predicted LED receives a blob.
- The drone pose at the capture stamp is unavailable.

---

### 5. Alternatives

- None selected.

---

### 6. Verification & Validation

#### 6.1 Verification

- No verification conditions. This document assigns no requirement identifiers.

#### 6.2 Acceptance

Seed set for host checks: 20 (match the scenario runner). Chi-square bands remain statistics on the traces; the claims below are the acceptance of the noise model tiers.

- **Ideal host** (fixed or hover camera, negligible lean image motion, default initial std): NEES and NIS average per degree of freedom inside the 95% band on at least 90% of counted steps. Wrong-LED-pair seeds: 0 of 20.
- **Pursuit-tilt raw host** (quad plant lean in the SITL envelope of `../simulation/quad-plant-design.md`, raw centroids, `gate_px = 5`, \(R\) from \(\sigma_c^2\) only): **expected FAIL** — association collapse, wrong pairs, or NEES outside the band. Negative control that the environment is hostile under detector-only \(R\). Reference demonstration: bag-matched host recreation (position RMS order 1–2 m, paired frames collapsed versus ideal).
- Widening `gate_px` alone (for example to 40 px) is not accepted as mitigation: it recovers lock by pairing the wrong LEDs.

#### 6.3 Limits

- A single run is not a verdict. Host acceptance uses the 20-seed set in §6.2.
- A parameter with no source supports no numerical claim.
- The simulator draws no sun and no glint.
- The SITL tilt envelope is measured on this stack; it is not field-validated.

---

### 7. Performance & Resource Considerations

- No resource bound is set.
- Work per accepted frame follows the number of associated LEDs. Image size stays with the detector.

---

### 8. Risks & Open Questions

- Requirement identifiers and verification conditions, if a later revision is to be traced. Affects §2 and §6.1.
- Follow failure under uncompensated pursuit tilt is stated in §1. How lean image motion enters \(R\) or association is open. Widening the gate alone is rejected in §6.2. Observation stabilize is a separate design (`stabilizer-design.md`), not a required path of this measurement model.
- The reprojection bound that separates the two planar solutions [5]. Affects §4.3.
- Whether beacon range is its own height measurement. Affects §4.2.
- \(\sigma_c\) remains `assumed` 0.3 px. The 6×6 pose covariance sources stay open. Affects §4.2.
- The explicit localization-variance equation of Thompson et al. [3], including pixel size and background. The collected text states the scaling with photon count and with background. Affects §4.2.

---

### 9. Development Plan

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. Projection and association | Predicted pixels and associated points | — | — | Written |
| 2. Innovation covariance | Centroid variance and the one 6×6 pose covariance | — | — | Written |

---

### 10. Revision History

| Revision | Date           | Author       | Description              |
|:---------|:---------------|:-------------|:-------------------------|
| 1.0 | December 3, 2026 | Grok 4.7 | Initial untraced outline of the measurement model. |
| 1.1 | December 3, 2026 | Claude | Follow extrinsics come from the quad plant's reported pose; camera-pose uncertainty waits for its covariance (Mr Scott, December 3). |
| 1.2 | December 4, 2026 | Claude | Split \(\sigma_c\) / \(\sigma_{\mathrm{pose}}\) / \(\sigma_{\mathrm{misc}}\); follow failure under pursuit tilt; acceptance tiers A–D (Mr Scott, December 4). |
| 1.3 | December 5, 2026 | Claude | Strip dropout / predictive-gate / compensated-PASS architecture; keep tilt FAIL as open risk. |

---

## References

[1] OpenCV, "Camera Calibration and 3D Reconstruction," *OpenCV 4.13.0 documentation*. [Online]. Available: https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html. Accessed: Dec. 3, 2026.

[2] V. Caglioti, F. Mainardi, M. Pilu, and D. G. Sorrenti, "Improving Pose Estimation Using Image, Sensor and Model Uncertainty," in *Proc. 5th British Machine Vision Conference*, York, UK, 1994, pp. 78.1–78.10.

[3] R. E. Thompson, D. R. Larson, and W. W. Webb, "Precise Nanometer Localization Analysis for Individual Fluorescent Probes," *Biophysical Journal*, vol. 82, no. 5, pp. 2775–2783, May 2002.

[4] S. Urban, J. Leitloff, and S. Hinz, "MLPnP — A Real-Time Maximum Likelihood Solution to the Perspective-n-Point Problem," *ISPRS Annals of the Photogrammetry, Remote Sensing and Spatial Information Sciences*, vol. III-3, pp. 131–138, 2016, doi: 10.5194/isprs-annals-III-3-131-2016.

[5] T. Collins and A. Bartoli, "Infinitesimal Plane-Based Pose Estimation," *Int J Comput Vis*, vol. 109, pp. 252–286, 2014, doi: 10.1007/s11263-014-0725-5.

[6] W. Zhang, W. Quan, and L. Guo, "Blurred Star Image Processing for Star Sensors under Dynamic Conditions," *Sensors*, vol. 12, no. 5, pp. 6712–6726, 2012, doi: 10.3390/s120506712.
