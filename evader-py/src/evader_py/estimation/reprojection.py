"""The rover estimate reprojected into one bore frame, and the semantic image drawn from it.

The rover estimator calls :func:`frame_reprojection` after each frame's update and publishes
the result (``evader_interfaces/RoverReprojection``). The companion's debug view node calls
:func:`draw_bore_semantic` to annotate the bore IR image with it: LED ids, the estimate's
LEDs, the update's pairs. The pixel reproduction of the frame is
:mod:`evader_py.estimation.ir_reproduction`.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import State
from evader_py.estimation.ekf_measurement import NoMeasurement, PixelUpdate, predict_pixels
from evader_py.geom.pinhole_frames import CameraGeometry


@dataclass(frozen=True)
class FrameReprojection:
    """One frame as the estimator used it. Pixels are (u, v); LED ids index the layout."""

    updated: bool
    pose_xy_yaw: tuple[float, float, float]
    led_ids: np.ndarray  # (k,) LEDs of the estimated pose inside the image
    reprojected_px: np.ndarray  # (k, 2) after this frame's update
    depth_m: np.ndarray  # (k,) along the optical axis
    matched_led_ids: np.ndarray  # (m,) LEDs the update used
    predicted_px: np.ndarray  # (m, 2) before the update
    centroids_px: np.ndarray  # (m, 2) the detector centroids they were paired with

    @property
    def rms_residual_px(self) -> float:
        """RMS of centroid minus prediction over the matched LEDs; NaN when none matched."""
        if len(self.matched_led_ids) == 0:
            return float("nan")
        return float(np.sqrt(np.mean(np.sum((self.centroids_px - self.predicted_px) ** 2, axis=1))))


def frame_reprojection(
    estimate: ekf.Estimate,
    draft: PixelUpdate | NoMeasurement,
    innovation: ekf.Innovation | None,
    layout_body: np.ndarray,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    geometry: CameraGeometry,
    beacon_height_m: float,
) -> FrameReprojection:
    """Reproject ``estimate`` (after this frame's update) and record the update's pairs.

    ``draft`` and ``innovation`` are the ones the update used (``innovation`` is None when
    nothing associated); their pair indices are rows of ``draft``, mapped here to LED ids.
    """
    prediction = predict_pixels(
        State(estimate.names, estimate.mean),
        layout_body,
        camera_position_m,
        rotation_map_from_optical,
        ekf.geometry_for(estimate, geometry),
        beacon_height_m,
    )
    inside = np.flatnonzero(prediction.in_image)
    matched, predicted, centroids = [], [], []
    if innovation is not None and isinstance(draft, PixelUpdate):
        measured = innovation.measured.reshape(-1, 2)
        before = innovation.predicted.reshape(-1, 2)
        for k, (row, _blob) in enumerate(innovation.pairs):
            matched.append(int(draft.led_index[row]))
            predicted.append(before[k])
            centroids.append(measured[k])
    pose = tuple(float(estimate.get(n)) for n in ("X", "Y", "phi"))
    return FrameReprojection(
        updated=innovation is not None,
        pose_xy_yaw=pose,  # type: ignore[arg-type]
        led_ids=inside.astype(int),
        reprojected_px=prediction.pixels[inside],
        depth_m=prediction.optical_z_m[inside],
        matched_led_ids=np.asarray(matched, dtype=int),
        predicted_px=np.asarray(predicted, dtype=float).reshape(-1, 2),
        centroids_px=np.asarray(centroids, dtype=float).reshape(-1, 2),
    )


# BGR, one per LED index (index 0..5); unidentified blobs are grey.
LED_COLORS_BGR = (
    (0, 0, 255),
    (0, 200, 0),
    (255, 128, 0),
    (0, 215, 255),
    (255, 0, 255),
    (255, 255, 0),
)
UNIDENTIFIED_BGR = (160, 160, 160)
TEXT_BGR = (255, 255, 255)


def led_color(led_id: int) -> tuple[int, int, int]:
    """Drawing colour of one LED index; grey for -1 (unidentified)."""
    if led_id < 0:
        return UNIDENTIFIED_BGR
    return LED_COLORS_BGR[led_id % len(LED_COLORS_BGR)]


def _pt(p: Sequence[float]) -> tuple[int, int]:
    return round(float(p[0])), round(float(p[1]))


def draw_bore_semantic(
    gray: np.ndarray,
    *,
    blobs_px: np.ndarray,
    blob_led_ids: Sequence[int] | None,
    reprojection: FrameReprojection | None,
    f_px: float,
    led_radius_m: float,
    status: str,
) -> np.ndarray:
    """The bore frame (BGR) with detections, the estimate's LEDs, and the update's residuals.

    - Each detected blob: a filled dot, coloured by its LED id (grey when unidentified).
    - Each LED of the estimated pose: a ring of the disk size the camera should see
      (``f_px * led_radius_m / depth``), in that LED's colour. This is what the camera
      should show at the estimated pose.
    - Each pair the update used: a line from the prediction before the update to its centroid.
    Detections are drawn last, on top.
    - One text line: ``status`` and the RMS residual.
    """
    image = cv2.cvtColor(np.ascontiguousarray(gray, dtype=np.uint8), cv2.COLOR_GRAY2BGR)
    rms = float("nan")
    if reprojection is not None:
        for before, centroid in zip(
            reprojection.predicted_px, reprojection.centroids_px, strict=True
        ):
            cv2.line(image, _pt(before), _pt(centroid), TEXT_BGR, 1, cv2.LINE_AA)
        for led, px, depth in zip(
            reprojection.led_ids, reprojection.reprojected_px, reprojection.depth_m, strict=True
        ):
            radius = max(2, round(f_px * led_radius_m / float(depth))) if depth > 0 else 2
            cv2.circle(image, _pt(px), radius, led_color(int(led)), 1, cv2.LINE_AA)
        rms = reprojection.rms_residual_px
    # Detections last, so they stay visible on top of the estimate's rings and lines.
    blobs = np.asarray(blobs_px, dtype=float).reshape(-1, 2)
    ids = list(blob_led_ids) if blob_led_ids is not None and len(blob_led_ids) == len(blobs) else []
    for i, blob in enumerate(blobs):
        cv2.circle(image, _pt(blob), 3, led_color(int(ids[i]) if ids else -1), -1)
    text = f"{status}  rms {rms:.2f} px" if np.isfinite(rms) else f"{status}  rms -"
    cv2.putText(image, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, TEXT_BGR, 1, cv2.LINE_AA)
    return image
