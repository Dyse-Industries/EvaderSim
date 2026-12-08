"""Draw simple overlays on RGB images for FPV views.

Operates on HxWx3 uint8 RGB arrays. Returns a copy; the input is unchanged.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence

import numpy as np

# BGR colors for OpenCV drawing on an RGB buffer after a temporary conversion.
_CYAN = (255, 255, 0)
_LIME = (0, 255, 0)
_YELLOW = (0, 255, 255)
_WHITE = (240, 240, 240)
_RED = (0, 0, 255)
_STATE_BGR = {"LOCKED": _LIME, "LOST": _RED, "COASTING": _YELLOW, "ACQUIRING": _WHITE}


def annotate(
    img: np.ndarray,
    *,
    label: str | None = None,
    points: Iterable[Sequence[float]] | None = None,
    boxes: Iterable[Sequence[float]] | None = None,
    seam_y: int | None = None,
) -> np.ndarray:
    """Return a copy of ``img`` with an optional state word, points, boxes, and seam."""
    import cv2

    if img.ndim != 3 or img.shape[2] != 3:
        raise ValueError("annotate expects an HxWx3 RGB image")
    out = np.ascontiguousarray(img.copy())
    bgr = cv2.cvtColor(out, cv2.COLOR_RGB2BGR)
    if seam_y is not None:
        y = int(np.clip(seam_y, 0, max(0, bgr.shape[0] - 1)))
        cv2.line(bgr, (0, y), (bgr.shape[1] - 1, y), _YELLOW, 1, cv2.LINE_8)
    if boxes is not None:
        for box in boxes:
            x0, y0, x1, y1 = (round(v) for v in box[:4])
            cv2.rectangle(bgr, (x0, y0), (x1, y1), _LIME, 1, cv2.LINE_8)
    if points is not None:
        for pt in points:
            u, v = round(pt[0]), round(pt[1])
            cv2.circle(bgr, (u, v), 2, _CYAN, -1, cv2.LINE_8)
    if label:
        _draw_state(bgr, label)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _draw_state(bgr: np.ndarray, label: str) -> None:
    """Draw one track word. ``LINE_8`` keeps the glyph on whole pixels of a small crop."""
    import cv2

    color = _STATE_BGR.get(label, _WHITE)
    org = (4, 14)
    font, scale, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
    cv2.putText(bgr, label, (org[0] + 1, org[1] + 1), font, scale, (0, 0, 0), thick, cv2.LINE_8)
    cv2.putText(bgr, label, org, font, scale, color, thick, cv2.LINE_8)
