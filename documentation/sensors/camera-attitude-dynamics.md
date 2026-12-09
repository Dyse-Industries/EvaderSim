# Quad-Camera Attitude Dynamics & Inversion

Models how quadcopter roll/pitch lean shifts a body-fixed downward camera's image plane, and how inverting that rotation maps FPV display frames back to a yaw-preserving nadir (or smoothed) reference frame.

- **Inputs:** Downward RGB camera intrinsics, its fixed optical mount rotation, and quad attitude from [`quad-pose-sensors.md`](quad-pose-sensors.md). The current display node approximates the RGB intrinsics from configured horizontal FOV and image dimensions; it does not use the [IR camera calibration](ir-camera-beacon-model.md).
- **Image inversion (FPV):** `evader_py.estimation.camera_attitude` — warps downward RGB frames for operator display ([`../simulation/fpv-design.md`](../simulation/fpv-design.md), [`../simulation/fpv-stabilization-research.md`](../simulation/fpv-stabilization-research.md)). Never feeds `beacon_detector` or `ugv_estimator` (the EKF handles quad tilt directly through its 3D camera pose measurement model).

## Equations

1. **Camera attitude in world frame:**

$$R_{\mathrm{cam}} = R_{\mathrm{world\_from\_base}}\, R_{\mathrm{base\_from\_optical}}$$

2. **Reference attitude** \(R_{\mathrm{ref}}\):
   - `nadir`: zero world roll and pitch, preserving measured quad yaw: \(R_{\mathrm{ref}} = R_z(\psi)\, R_{\mathrm{base\_from\_optical}}\).
   - `smooth`: spherical EMA (`slerp`) of recent \(R_{\mathrm{cam}}\).

3. **Inverse rotation & pinhole homography:**

$$R_{\mathrm{corr}} = R_{\mathrm{ref}}^{\mathsf{T}}\, R_{\mathrm{cam}}, \qquad \tilde{\mathbf{u}}' \sim K\, R_{\mathrm{corr}}\, K^{-1}\, \tilde{\mathbf{u}}$$

For a near-nadir target, uncompensated tilt \(\theta\) shifts image points by \(\approx f\tan\theta\) (at 18 m and \(f_x \approx 1109\), 8.5° SITL p95 tilt shifts the image by ≈ 173 px).

## Inversion Pseudocode

```text
invert_camera_attitude(R_world_from_base, R_base_from_optical, K, ref="nadir"):
  R_cam = R_world_from_base @ R_base_from_optical
  R_ref = R_z(yaw(R_world_from_base)) @ R_base_from_optical if ref == "nadir" else slerp(R_smooth, R_cam, alpha)
  R_corr = R_ref^T @ R_cam
  H = K @ R_corr @ K^-1
  return H, R_ref

# FPV path: warp full image
warped_img = warpPerspective(img, H)
```

## Pipeline Contract (`fpv_attitude_warp`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Synthesize** | Design target (`cutoff_hz`), `models/camera.json` (`fps`) | `config/<sim\|field>.yaml` (`attitude_alpha` when `attitude_ref == "smooth"`) |
| **Live** | `config/<sim\|field>.yaml` (`hfov_deg`, `down_mount_quat_xyzw`, `attitude_stabilize`, `attitude_ref`, `attitude_alpha`), `/uav/bore_rgb/image_raw`, `/uav/mavros/local_position/odom` | Derotated RGB stream in `evader_operator/fpv` |

## Open

- Timestamp lag between image capture and odom attitude misaligns \(R_{\mathrm{corr}}\).

## Notebooks

- **Sizing & tuning** (`analysis/tuning/`): `attitude_alpha` (`attitude_ref == "smooth"`) computed analytically (**Model**, `Pre: Synthesize`) from design target `cutoff_hz` and `models/camera.json` `fps` (never feeds `beacon_detector` or `ugv_estimator`).
