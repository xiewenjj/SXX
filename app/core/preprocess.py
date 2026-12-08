from __future__ import annotations

import cv2
import numpy as np


def preprocess_image(
    image: np.ndarray,
    *,
    use_clahe: bool = True,
    use_bilateral: bool = True,
    use_color_correction: bool = True,
    suppress_highlights: bool = False,
) -> np.ndarray:
    """Enhance an image while preserving the BGR interface used by OpenCV/YOLO."""
    if image is None or image.size == 0:
        raise ValueError("输入图像为空")
    out = image.copy()

    if suppress_highlights:
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
        # Specular highlights are approximated by high value + low saturation.
        highlight = cv2.inRange(hsv, np.array([0, 0, 242]), np.array([180, 65, 255]))
        if cv2.countNonZero(highlight) > 0:
            out = cv2.inpaint(out, highlight, 3, cv2.INPAINT_TELEA)

    if use_color_correction:
        # Mild gray-world white balance; gain clipping avoids aggressive hue shifts.
        means = out.reshape(-1, 3).mean(axis=0)
        target = float(means.mean())
        gains = np.clip(target / np.maximum(means, 1.0), 0.85, 1.15)
        out = np.clip(out.astype(np.float32) * gains.reshape(1, 1, 3), 0, 255).astype(np.uint8)

    if use_bilateral:
        out = cv2.bilateralFilter(out, d=7, sigmaColor=45, sigmaSpace=45)

    if use_clahe:
        lab = cv2.cvtColor(out, cv2.COLOR_BGR2LAB)
        l_channel, a_channel, b_channel = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        l_channel = clahe.apply(l_channel)
        out = cv2.cvtColor(cv2.merge((l_channel, a_channel, b_channel)), cv2.COLOR_LAB2BGR)
        # A mild HSV saturation-channel enhancement complements LAB luminance CLAHE.
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
        hue, saturation, value = cv2.split(hsv)
        saturation = cv2.createCLAHE(clipLimit=1.3, tileGridSize=(8, 8)).apply(saturation)
        out = cv2.cvtColor(cv2.merge((hue, saturation, value)), cv2.COLOR_HSV2BGR)

    return out
