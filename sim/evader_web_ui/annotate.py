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
_ORANGE = (0, 165, 255)


def annotate(
    img: np.ndarray,
    *,
    label: str | None = None,
    lines: Sequence[str] | None = None,
    batteries: Sequence[tuple[str, float | None]] | None = None,
    points: Iterable[Sequence[float]] | None = None,
    boxes: Iterable[Sequence[float]] | None = None,
    seam_y: int | None = None,
) -> np.ndarray:
    """Return a copy of ``img`` with optional HUD, points, boxes, and a seam line."""
    import cv2

    if img.ndim != 3 or img.shape[2] != 3:
        raise ValueError("annotate expects an HxWx3 RGB image")
    out = np.ascontiguousarray(img.copy())
    bgr = cv2.cvtColor(out, cv2.COLOR_RGB2BGR)
    if seam_y is not None:
        y = int(np.clip(seam_y, 0, max(0, bgr.shape[0] - 1)))
        cv2.line(bgr, (0, y), (bgr.shape[1] - 1, y), _YELLOW, 1, cv2.LINE_AA)
    if boxes is not None:
        for box in boxes:
            x0, y0, x1, y1 = (round(v) for v in box[:4])
            cv2.rectangle(bgr, (x0, y0), (x1, y1), _LIME, 1, cv2.LINE_AA)
    if points is not None:
        for pt in points:
            u, v = round(pt[0]), round(pt[1])
            cv2.circle(bgr, (u, v), 2, _CYAN, -1, cv2.LINE_AA)
    if label:
        cv2.putText(bgr, label, (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, _LIME, 1, cv2.LINE_AA)
    if lines:
        y = 24 if label else 12
        for line in lines:
            cv2.putText(bgr, line, (4, y), cv2.FONT_HERSHEY_SIMPLEX, 0.3, _WHITE, 1, cv2.LINE_AA)
            y += 11
    if batteries:
        _draw_batteries(bgr, batteries)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _draw_batteries(bgr: np.ndarray, batteries: Sequence[tuple[str, float | None]]) -> None:
    """Draw named battery bars in the top-right corner."""
    import cv2

    bar_w, bar_h, gap = 40, 6, 3
    x1 = bgr.shape[1] - 4
    y = 4
    for name, pct in batteries:
        x0 = x1 - bar_w
        cv2.rectangle(bgr, (x0, y), (x1, y + bar_h), _WHITE, 1, cv2.LINE_AA)
        if pct is None:
            text = f"{name} ?"
            color = _YELLOW
        else:
            fill = max(0.0, min(1.0, float(pct) / 100.0))
            color = _LIME if fill >= 0.4 else _ORANGE if fill >= 0.2 else _RED
            if fill > 0:
                xf = x0 + 1 + round((bar_w - 2) * fill)
                cv2.rectangle(bgr, (x0 + 1, y + 1), (xf, y + bar_h - 1), color, -1)
            text = f"{name} {pct:.0f}%"
        cv2.putText(
            bgr,
            text,
            (x0 - 4 - 5 * len(text), y + bar_h),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.28,
            color,
            1,
            cv2.LINE_AA,
        )
        y += bar_h + gap
