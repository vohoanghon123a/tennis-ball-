import cv2
import numpy as np

from tennis_ai_detection.ai_node import estimate_ball_circle


def test_circle_estimator_recovers_partially_occluded_ball():
    frame = np.zeros((160, 160, 3), dtype=np.uint8)
    cv2.circle(frame, (80, 80), 24, (20, 240, 220), thickness=-1)
    # Simulate another object covering the right side of the ball.
    cv2.rectangle(frame, (91, 45), (130, 115), (30, 30, 30), thickness=-1)

    result = estimate_ball_circle(frame, 55.0, 55.0, 94.0, 105.0)
    assert result is not None
    cx, cy, diameter, quality = result
    assert abs(cx - 80.0) < 4.0
    assert abs(cy - 80.0) < 4.0
    assert abs(diameter - 48.0) < 8.0
    assert quality >= 0.20
