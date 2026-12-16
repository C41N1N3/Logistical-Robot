"""Unit tests for OpenCV perception and PID controller logic."""

import cv2
from logistic_control.vision_pid import analyze_frame, PerceptionConfig, PIDController
import numpy as np


def _make_blank_floor(width: int = 320, height: int = 240) -> np.ndarray:
    return np.full((height, width, 3), 215, dtype=np.uint8)


def test_pid_proportional_and_clamping():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0, max_output=1.0)
    assert abs(pid.compute(0.25, 0.05) - 0.5) < 1e-6
    assert abs(pid.compute(1.0, 0.05) - 1.0) < 1e-6
    assert abs(pid.compute(-1.0, 0.05) - (-1.0)) < 1e-6


def test_pid_integral_and_reset():
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0, max_integral=0.5, max_output=2.0)
    out1 = pid.compute(0.4, 1.0)
    assert abs(out1 - 0.4) < 1e-6
    out2 = pid.compute(0.4, 1.0)
    assert abs(out2 - 0.5) < 1e-6  # clamped by max_integral
    pid.reset()
    out3 = pid.compute(0.1, 1.0)
    assert abs(out3 - 0.1) < 1e-6


def test_detect_centered_and_offset_line():
    cfg = PerceptionConfig()

    # Centered line
    img_center = _make_blank_floor()
    cv2.rectangle(img_center, (148, 0), (172, 239), (15, 15, 15), -1)
    res_c, _ = analyze_frame(img_center, cfg)
    assert res_c.line_found
    assert abs(res_c.normalized_error) < 0.05
    assert not res_c.intersection_detected
    assert not res_c.column_marker_detected

    # Line shifted to the right -> positive error
    img_right = _make_blank_floor()
    cv2.rectangle(img_right, (220, 0), (244, 239), (15, 15, 15), -1)
    res_r, _ = analyze_frame(img_right, cfg)
    assert res_r.line_found
    assert res_r.normalized_error > 0.3

    # Line shifted to the left -> negative error
    img_left = _make_blank_floor()
    cv2.rectangle(img_left, (60, 0), (84, 239), (15, 15, 15), -1)
    res_l, _ = analyze_frame(img_left, cfg)
    assert res_l.line_found
    assert res_l.normalized_error < -0.3


def test_detect_line_lost():
    cfg = PerceptionConfig()
    img = _make_blank_floor()
    res, _ = analyze_frame(img, cfg)
    assert not res.line_found
    assert not res.intersection_detected


def test_detect_intersection_and_column_marker():
    cfg = PerceptionConfig()
    img = _make_blank_floor()
    # Vertical line + horizontal cross-bar inside ROI
    cv2.rectangle(img, (148, 0), (172, 239), (15, 15, 15), -1)
    cv2.rectangle(img, (0, 160), (319, 192), (15, 15, 15), -1)
    # Blue column marker on the left
    cv2.rectangle(img, (20, 155), (70, 195), (220, 50, 20), -1)

    res, debug_img = analyze_frame(img, cfg, draw_debug=True)
    assert res.line_found
    assert res.intersection_detected
    assert res.column_marker_detected
    assert debug_img is not None
    assert debug_img.shape == img.shape
