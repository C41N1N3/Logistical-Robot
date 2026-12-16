"""Pure OpenCV perception and PID controller utilities for line following."""

from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class PerceptionConfig:
    """Configuration for downward-camera line, intersection, and marker detection."""

    line_mode: str = 'dark'  # 'dark' or 'hsv'
    dark_threshold: int = 80
    line_hsv_lower: Sequence[int] = field(default_factory=lambda: [0, 0, 0])
    line_hsv_upper: Sequence[int] = field(default_factory=lambda: [180, 255, 80])
    marker_hsv_lower: Sequence[int] = field(default_factory=lambda: [100, 120, 70])
    marker_hsv_upper: Sequence[int] = field(default_factory=lambda: [130, 255, 255])
    roi_top_ratio: float = 0.55
    roi_bottom_ratio: float = 1.0
    min_line_area: float = 300.0
    intersection_width_ratio: float = 0.55
    intersection_fill_ratio: float = 0.15
    marker_min_area: float = 400.0


@dataclass
class PerceptionResult:
    """Output of a single downward-camera frame analysis."""

    line_found: bool = False
    normalized_error: float = 0.0  # -1.0 (line on left) to +1.0 (line on right)
    centroid_x: int = 0
    centroid_y: int = 0
    intersection_detected: bool = False
    column_marker_detected: bool = False
    line_area: float = 0.0
    line_width_ratio: float = 0.0
    marker_area: float = 0.0


class PIDController:
    """Discrete PID controller with integral anti-windup and output clamping."""

    def __init__(
        self,
        kp: float = 1.4,
        ki: float = 0.0,
        kd: float = 0.25,
        max_integral: float = 1.0,
        max_output: float = 1.5,
    ) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_integral = abs(float(max_integral))
        self.max_output = abs(float(max_output))
        self._integral = 0.0
        self._prev_error: Optional[float] = None

    def reset(self) -> None:
        """Reset integral accumulator and derivative history."""
        self._integral = 0.0
        self._prev_error = None

    def compute(self, error: float, dt: float) -> float:
        """Compute clamped PID control output for the given error and timestep."""
        if dt <= 0.0:
            dt = 1e-3

        self._integral += error * dt
        self._integral = max(-self.max_integral, min(self.max_integral, self._integral))

        if self._prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._prev_error) / dt
        self._prev_error = error

        output = (self.kp * error) + (self.ki * self._integral) + (self.kd * derivative)
        return max(-self.max_output, min(self.max_output, output))


def _segment_line_mask(roi_bgr: np.ndarray, cfg: PerceptionConfig) -> np.ndarray:
    """Extract binary mask of the floor guide line inside the ROI."""
    blurred = cv2.GaussianBlur(roi_bgr, (5, 5), 0)

    if cfg.line_mode == 'hsv':
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        lower = np.array(cfg.line_hsv_lower, dtype=np.uint8)
        upper = np.array(cfg.line_hsv_upper, dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
    else:
        gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, int(cfg.dark_threshold), 255, cv2.THRESH_BINARY_INV)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _segment_marker_mask(roi_bgr: np.ndarray, cfg: PerceptionConfig) -> np.ndarray:
    """Extract binary mask of colored column/rack markers inside the ROI."""
    blurred = cv2.GaussianBlur(roi_bgr, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    lower = np.array(cfg.marker_hsv_lower, dtype=np.uint8)
    upper = np.array(cfg.marker_hsv_upper, dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def analyze_frame(
    bgr_image: np.ndarray,
    cfg: PerceptionConfig,
    draw_debug: bool = False,
) -> Tuple[PerceptionResult, Optional[np.ndarray]]:
    """Detect floor line centroid, intersections, and column markers in a BGR frame."""
    result = PerceptionResult()
    if bgr_image is None or bgr_image.size == 0:
        return result, None

    height, width = bgr_image.shape[:2]
    top_y = max(0, min(height - 1, int(height * cfg.roi_top_ratio)))
    bot_y = max(top_y + 1, min(height, int(height * cfg.roi_bottom_ratio)))
    roi = bgr_image[top_y:bot_y, :]
    roi_h, roi_w = roi.shape[:2]

    line_mask = _segment_line_mask(roi, cfg)
    marker_mask = _segment_marker_mask(roi, cfg)

    # 1. Line contour & centroid detection
    contours, _ = cv2.findContours(line_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        largest = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(largest))
        result.line_area = area

        if area >= cfg.min_line_area:
            moments = cv2.moments(largest)
            if moments['m00'] > 0.0:
                cx = int(moments['m10'] / moments['m00'])
                cy = int(moments['m01'] / moments['m00']) + top_y
                result.line_found = True
                result.centroid_x = cx
                result.centroid_y = cy
                center_x = width / 2.0
                result.normalized_error = float((cx - center_x) / max(center_x, 1.0))

            # Intersection detection: wide horizontal line span + sufficient fill
            _, _, bbox_w, _ = cv2.boundingRect(largest)
            width_ratio = float(bbox_w) / float(max(roi_w, 1))
            fill_ratio = float(cv2.countNonZero(line_mask)) / float(max(roi_h * roi_w, 1))
            result.line_width_ratio = width_ratio
            if (
                width_ratio >= cfg.intersection_width_ratio
                and fill_ratio >= cfg.intersection_fill_ratio
            ):
                result.intersection_detected = True

    # 2. Column/rack marker detection
    marker_contours, _ = cv2.findContours(
        marker_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if marker_contours:
        largest_marker = max(marker_contours, key=cv2.contourArea)
        marker_area = float(cv2.contourArea(largest_marker))
        result.marker_area = marker_area
        if marker_area >= cfg.marker_min_area:
            result.column_marker_detected = True

    debug_img = None
    if draw_debug:
        debug_img = bgr_image.copy()
        # Draw ROI rectangle
        cv2.rectangle(debug_img, (0, top_y), (width - 1, bot_y - 1), (255, 255, 0), 2)
        # Draw image center reference line
        cv2.line(debug_img, (width // 2, top_y), (width // 2, bot_y), (200, 200, 200), 1)

        if result.line_found:
            cv2.circle(debug_img, (result.centroid_x, result.centroid_y), 7, (0, 0, 255), -1)
            cv2.line(
                debug_img,
                (width // 2, result.centroid_y),
                (result.centroid_x, result.centroid_y),
                (0, 255, 0),
                2,
            )

        status_parts = [f'err={result.normalized_error:+.2f}']
        if not result.line_found:
            status_parts.append('LINE_LOST')
        if result.intersection_detected:
            status_parts.append('INTERSECTION')
        if result.column_marker_detected:
            status_parts.append('MARKER')

        cv2.putText(
            debug_img,
            ' | '.join(status_parts),
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    return result, debug_img
