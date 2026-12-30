"""Pure geometry and measurement models for beacon, camera, and detector."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from evader_py.estimation.description import (
    DEFAULT_ROVER_MODEL,
    PARAMS_DIR,
    led_disk_radius,
    model_urdf_text,
    rover_geometry_from_urdf,
)
from evader_py.evader_model import EvaderModel

_NOMINAL_URDF = model_urdf_text(DEFAULT_ROVER_MODEL)
_DEFAULT_LEDS_BEACON_M: tuple[tuple[float, float, float], ...] = tuple(
    (float(row[0]), float(row[1]), float(row[2]))
    for row in rover_geometry_from_urdf(_NOMINAL_URDF)[0]
)
_DEFAULT_LED_RADIUS_M = led_disk_radius(_NOMINAL_URDF)


class BeaconParams(EvaderModel):
    """Active NIR LED constellation in the rover's beacon frame (N x 3, meters).

    The default comes directly from the ``rover`` URDF layout (``led_0`` .. ``led_3``).
    """

    leds_beacon_m: tuple[tuple[float, float, float], ...] = _DEFAULT_LEDS_BEACON_M
    led_radius_m: float = _DEFAULT_LED_RADIUS_M
    led_intensity_dn: float = 255.0

    @classmethod
    def from_robot(cls, robot: str) -> BeaconParams:
        """``assets/params/beacon.json`` with the LED layout and radius from ``robot``'s URDF."""
        urdf = model_urdf_text(robot)
        return cls.load(PARAMS_DIR / "beacon.json").model_copy(
            update={
                "leds_beacon_m": tuple(map(tuple, rover_geometry_from_urdf(urdf)[0].tolist())),
                "led_radius_m": led_disk_radius(urdf),
            }
        )

    @property
    def points(self) -> np.ndarray:
        """Return LED positions as an (N, 3) float array."""
        return np.asarray(self.leds_beacon_m, dtype=float)


class CameraParams(EvaderModel):
    """Pinhole camera intrinsics (covers both BoreCamera and ForwardIrCamera)."""

    width_px: int = 640
    height_px: int = 480
    fx: float = 554.0
    fy: float = 554.0
    cx: float = 320.0
    cy: float = 240.0
    min_depth_m: float = 0.2


@dataclass(frozen=True)
class DetectorParams:
    """Empirical detector noise and dropout characteristics."""

    pixel_std_px: float = 1.5
    dropout_prob: float = 0.02
    max_range_m: float = 25.0


class CameraModel:
    """Pure pinhole projection and analytical Jacobians (OpenCV optical frame: +z forward, +x right, +y down)."""

    def __init__(self, params: CameraParams) -> None:
        """Initialize the camera model with the given parameters."""
        self.params = params

    def project(
        self, pts_world: np.ndarray, R_wc: np.ndarray, t_wc: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Project (N, 3) world points -> (uv (N,2), visible (N,), pts_cam (N,3))."""
        p = self.params
        pts_cam = (pts_world - t_wc) @ R_wc
        z = pts_cam[:, 2]
        valid_z = z > p.min_depth_m
        z_safe = np.where(valid_z, z, 1.0)

        u = p.fx * (pts_cam[:, 0] / z_safe) + p.cx
        v = p.fy * (pts_cam[:, 1] / z_safe) + p.cy
        uv = np.column_stack([u, v])

        visible = valid_z & (u >= 0.0) & (u < p.width_px) & (v >= 0.0) & (v < p.height_px)
        return uv, visible, pts_cam

    def project_jacobian_cam(self, pt_cam: np.ndarray) -> np.ndarray:
        """Analytical 2x3 Jacobian d(u, v) / d(X_c, Y_c, Z_c)."""
        p = self.params
        x, y, z = pt_cam
        inv_z = 1.0 / z
        inv_z2 = inv_z * inv_z
        return np.array(
            [
                [p.fx * inv_z, 0.0, -p.fx * x * inv_z2],
                [0.0, p.fy * inv_z, -p.fy * y * inv_z2],
            ],
            dtype=float,
        )

    def project_image(
        self,
        led_pos_cam: np.ndarray,
        beacon: BeaconParams | None = None,
        led_radius_m: float | np.ndarray | None = None,
        led_intensity: float | np.ndarray | None = None,
        background_dn: float = 1.0,
        led_normals_cam: np.ndarray | None = None,
        supersample: int = 8,
    ) -> np.ndarray:
        """Render a mono8 IR image from camera-frame LED poses, radius (m), and intensity (DN)."""
        p = self.params
        b = beacon or BeaconParams()
        pts = np.asarray(led_pos_cam, dtype=float).reshape(-1, 3)
        n = len(pts)
        r_val = b.led_radius_m if led_radius_m is None else led_radius_m
        i_val = b.led_intensity_dn if led_intensity is None else led_intensity
        radii = np.broadcast_to(np.asarray(r_val, dtype=float), (n,))
        intensities = np.broadcast_to(np.asarray(i_val, dtype=float), (n,))
        normals = (
            np.asarray(led_normals_cam, dtype=float).reshape(-1, 3)
            if led_normals_cam is not None
            else None
        )

        image = np.full((p.height_px, p.width_px), float(background_dn), dtype=np.float32)
        s = int(supersample)
        offsets = (np.arange(s) + 0.5) / s - 0.5

        for i in range(n):
            x, y, z = pts[i]
            if z <= p.min_depth_m:
                continue
            if normals is not None and float(np.dot(normals[i], pts[i])) >= 0.0:
                continue
            uc = p.fx * (x / z) + p.cx
            vc = p.fy * (y / z) + p.cy
            ru = p.fx * float(radii[i]) / z
            rv = p.fy * float(radii[i]) / z
            if ru <= 0.0 or rv <= 0.0:
                continue

            u0 = max(0, int(np.floor(uc - ru)) - 1)
            v0 = max(0, int(np.floor(vc - rv)) - 1)
            u1 = min(p.width_px, int(np.ceil(uc + ru)) + 2)
            v1 = min(p.height_px, int(np.ceil(vc + rv)) + 2)
            if u1 <= u0 or v1 <= v0:
                continue

            us = (np.arange(u0, u1)[:, None] + offsets).ravel()
            vs = (np.arange(v0, v1)[:, None] + offsets).ravel()
            du = (us[None, :] - uc) / ru
            dv = (vs[:, None] - vc) / rv
            inside = (du * du + dv * dv) <= 1.0
            coverage = inside.reshape(v1 - v0, s, u1 - u0, s).mean(axis=(1, 3))
            if float(coverage.sum()) <= 0.0:
                continue

            level = float(background_dn) + (float(intensities[i]) - float(background_dn)) * coverage
            patch = image[v0:v1, u0:u1]
            np.maximum(patch, level, out=patch)

        return np.clip(np.rint(image), 0, 255).astype(np.uint8)


class PerceptionModel:
    """Couples Beacon + Camera + Detector for both quick-sims and EKF measurement updates."""

    def __init__(
        self,
        beacon: BeaconParams,
        camera: CameraParams,
        detector: DetectorParams | None = None,
    ) -> None:
        """Initialize the perception model with the given parameters."""
        self.beacon = beacon
        self.camera = CameraModel(camera)
        self.detector = detector or DetectorParams()

    def leds_world(self, rover_pos: np.ndarray, rover_rpy: np.ndarray) -> np.ndarray:
        """Transform beacon LEDs from rover body frame to world frame."""
        R_wr = Rotation.from_euler("xyz", rover_rpy).as_matrix()
        return self.beacon.points @ R_wr.T + rover_pos

    def observe_pixels(
        self,
        rover_pos: np.ndarray,
        rover_rpy: np.ndarray,
        R_wc: np.ndarray,
        t_wc: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Deterministic pixel locations and visibility mask for all beacon LEDs."""
        pts_w = self.leds_world(rover_pos, rover_rpy)
        uv, visible, pts_cam = self.camera.project(pts_w, R_wc, t_wc)
        in_range = np.linalg.norm(pts_cam, axis=1) <= self.detector.max_range_m
        return uv, visible & in_range

    def simulate_pixels(
        self,
        rover_pos: np.ndarray,
        rover_rpy: np.ndarray,
        R_wc: np.ndarray,
        t_wc: np.ndarray,
        rng: np.random.Generator,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Noisy pixel detections with per-LED dropout for quick-sims."""
        uv, visible = self.observe_pixels(rover_pos, rover_rpy, R_wc, t_wc)
        keep = visible & (rng.random(len(visible)) >= self.detector.dropout_prob)
        noisy_uv = uv + rng.normal(0.0, self.detector.pixel_std_px, size=uv.shape)
        return noisy_uv, keep
