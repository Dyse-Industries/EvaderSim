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
  - **Follow**: the quad leans, the car sits off nadir, and the forward camera may see the car. The extrinsics come from the quad plant's reported pose (`../simulation/quad-plant-design.md`): its lean, an off-nadir car, and a pose missing at the capture stamp.
  - **Dropout**: LEDs are missing, an extra blob is present, or the drone pose is absent at the capture stamp.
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
- Pieces: association of blobs to LEDs, pinhole prediction, innovation covariance, and a pose correction only when one planar solution is separated from the other.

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

- The pixel measurement budget has three terms. Association and \(R\) must use all that apply; treating camera-pose image motion as if it were detector centroid noise overstates information and understates the gate need.

| Term | Symbol | Role | Status / source |
| :--- | :--- | :--- | :--- |
| Detector centroid | \(\sigma_c\) | Photometric / blob centre-of-mass on a still frame | `assumed` 0.3 px (sizing note) |
| Camera-pose image motion | \(\sigma_{\mathrm{pose}}\) | Mapped lean and navigation error into the image | Required when no pose covariance is published; provisional SITL envelope in `../simulation/quad-plant-design.md` |
| Model / timing | \(\sigma_{\mathrm{misc}}\) | Exposure smear, stamp skew | Open; not sized from bag `2026-12-04_19-27-34` |

- For a near-nadir target, body tilt \(\theta\) shifts the image by about \(f\tan\theta\). Provisional image-plane disturbance uses the plant/SITL tilt envelope (commanded lean), not white navigation attitude noise alone.
- Until the quad publishes a pose covariance, \(\sigma_{\mathrm{pose}}\) still enters association and \(R\) budgeting through that envelope. Publishing a pose covariance amends how \(\sigma_{\mathrm{pose}}\) is formed; it does not remove the term.
- A predicted LED with no centroid is not a row of the update. A covariance per LED and intrinsic uncertainty are not added.
- The pose measurement has one 6×6 covariance. It is additive white Gaussian noise on the translation and the Rodrigues vector.
- Range variance \(\sigma_Z = Z^2 \sigma_c / (f \rho_{rms})\) from the sizing note is the variance of a range output. It is not a row of either covariance.
- Working precision is float64, the precision the companion estimator already uses.

#### 4.3 Pose correction

```python
def pose_correction(
    associated: Sequence[AssociatedPoint],
    candidate_poses: Sequence[RigidTransform],
    reprojection_rms_px: Sequence[float],
) -> RigidTransform | None: ...
```

- A pose correction exists when one pose is the maximum-likelihood pose of the associated points and its reprojection is separated from the other planar solution.
- The filter does not form a covariance for that choice. Its pose measurement noise is the one 6×6 in §4.2. Redundancy is \(b = 2N - 6\) [4]. Four points leave a redundancy of 2. Three points leave a redundancy of 0: every assignment fits, and there is no pose correction. The associated points of §4.1 remain the correction.
- A planar target has two poses, reflections about the line of sight. When the two reprojection errors are indistinguishable, both stand. The bound that separates them is application-specific [5] and is unset (§8).
- Three points admit up to four poses [4], [5].

#### 4.4 Exposure and missing points

- The measurement time is the middle of the exposure. Motion during the exposure integrates the point along its track, and the blur kernel is uniform along that segment [6].
- Smear lowers the peak. Past that point the spot is not extracted [6]. A missing LED omits that point. Points that still associate remain in the correction.
- An extra blob that fails association is omitted. It does not enlarge the centroid variance.
- `camera-localization-sizing.md` treats a uniform streak's centroid as the mid-exposure position until the streak merges with a neighbor or the peak contrast fails.

#### 4.5 Error handling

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

- **Ideal host** (fixed or hover camera, \(\sigma_{\mathrm{pose}}\approx 0\), default initial std): NEES and NIS average per degree of freedom inside the 95% band on at least 90% of counted steps. Wrong-LED-pair seeds: 0 of 20.
- **Pursuit-tilt raw host** (quad plant lean in the SITL envelope of `../simulation/quad-plant-design.md`, raw centroids, `gate_px = 5`, \(R\) from \(\sigma_c^2\) only): **expected FAIL** — association collapse, wrong pairs, or NEES outside the band. Negative control that the environment is hostile under detector-only \(R\). Reference demonstration: bag-matched host recreation (position RMS order 1–2 m, paired frames collapsed versus ideal).
- **Pursuit-tilt compensated host**: NEES, NIS, and position bounds wait for a Ready design that motion-compensates association or stabilizes the IR image before associate. No PASS threshold here for a path that does not exist yet.
- Widening `gate_px` alone (for example to 40 px) is not accepted as mitigation: it recovers lock by pairing the wrong LEDs.

#### 6.3 Limits

- A single run is not a verdict. Host acceptance uses the 20-seed set in §6.2.
- A parameter with no source supports no numerical claim.
- The simulator draws no sun and no glint. A glint case exercised only in the layout notebook does not establish the outdoor case.
- The SITL tilt envelope is measured on this stack; it is not field-validated.

---

### 7. Performance & Resource Considerations

- No resource bound is set.
- Work per accepted frame follows the number of associated LEDs. Image size stays with the detector.

---

### 8. Risks & Open Questions

- Requirement identifiers and verification conditions, if a later revision is to be traced. Affects §2 and §6.1.
- Follow failure under uncompensated pursuit tilt is stated in §1. Preprogrammed-path and dropout failure shapes remain open.
- Uncompensated pursuit tilt makes `gate_px = 5` inconsistent with \(\sigma_{\mathrm{pose}}\). Either enlarge the measurement model (pose in \(R\) plus a predictive gate) or stabilize the IR image before associate. Widening the gate alone is rejected in §6.2.
- The reprojection bound that separates the two planar solutions [5]. Affects §4.3.
- Whether beacon range is its own height measurement. Affects §4.2.
- \(\sigma_c\) remains `assumed` 0.3 px; \(\sigma_{\mathrm{pose}}\) uses the provisional SITL envelope until a pose covariance or a field tilt record replaces it. The 6×6 pose covariance sources stay open. Affects §4.2.
- \(\sigma_{\mathrm{misc}}\) (exposure smear, stamp skew) is unset. Affects §4.2.
- The explicit localization-variance equation of Thompson et al. [3], including pixel size and background. The collected text states the scaling with photon count and with background. Affects §4.2.
- Forward-camera tilt, lens, and follow gain (`../perception/led-layout-optimization.ipynb`). Affects §4.1.

---

### 9. Development Plan

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. Projection and association | Predicted pixels and associated points | — | — | Planned |
| 2. Innovation covariance | Centroid variance and the one 6×6 pose covariance | — | — | Written |
| 3. Conditional pose correction | Pose correction when one planar solution is separated | — | — | Planned |

---

### 10. Revision History

| Revision | Date           | Author       | Description              |
|:---------|:---------------|:-------------|:-------------------------|
| 1.0 | December 3, 2026 | Grok 4.7 | Initial untraced outline of the measurement model. |
| 1.1 | December 3, 2026 | Claude | Follow extrinsics come from the quad plant's reported pose; camera-pose uncertainty waits for its covariance (Mr Scott, December 3). |
| 1.2 | December 4, 2026 | Claude | Split \(\sigma_c\) / \(\sigma_{\mathrm{pose}}\) / \(\sigma_{\mathrm{misc}}\); follow failure under pursuit tilt; acceptance tiers A–D (Mr Scott, December 4). |

---

## References

[1] OpenCV, "Camera Calibration and 3D Reconstruction," *OpenCV 4.13.0 documentation*. [Online]. Available: https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html. Accessed: Dec. 3, 2026.

[2] V. Caglioti, F. Mainardi, M. Pilu, and D. G. Sorrenti, "Improving Pose Estimation Using Image, Sensor and Model Uncertainty," in *Proc. 5th British Machine Vision Conference*, York, UK, 1994, pp. 78.1–78.10.

[3] R. E. Thompson, D. R. Larson, and W. W. Webb, "Precise Nanometer Localization Analysis for Individual Fluorescent Probes," *Biophysical Journal*, vol. 82, no. 5, pp. 2775–2783, May 2002.

[4] S. Urban, J. Leitloff, and S. Hinz, "MLPnP — A Real-Time Maximum Likelihood Solution to the Perspective-n-Point Problem," *ISPRS Annals of the Photogrammetry, Remote Sensing and Spatial Information Sciences*, vol. III-3, pp. 131–138, 2016, doi: 10.5194/isprs-annals-III-3-131-2016.

[5] T. Collins and A. Bartoli, "Infinitesimal Plane-Based Pose Estimation," *Int J Comput Vis*, vol. 109, pp. 252–286, 2014, doi: 10.1007/s11263-014-0725-5.

[6] W. Zhang, W. Quan, and L. Guo, "Blurred Star Image Processing for Star Sensors under Dynamic Conditions," *Sensors*, vol. 12, no. 5, pp. 6712–6726, 2012, doi: 10.3390/s120506712.
