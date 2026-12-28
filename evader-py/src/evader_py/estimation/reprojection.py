"""The rover estimate reprojected into one bore frame, and the semantic image drawn from it.

The companion's debug view node calls :func:`draw_bore_semantic` to annotate the bore IR
image with LED ids, the estimate's LEDs, and the update's pairs.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np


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
