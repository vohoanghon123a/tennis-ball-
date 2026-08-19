import math

from tennis_distance.distance import (
    calculate_ball_geometry,
    calculate_ground_plane_geometry,
    fuse_ground_and_size,
)


FOCAL_PX = 33.0 * 500.0 / 67.0


def test_calibration_sample_returns_known_distance():
    result = calculate_ball_geometry(
        160.0, 160.0, 143.5, 143.5, 176.5, 176.5, FOCAL_PX
    )
    assert result is not None
    assert math.isclose(result[5], 500.0)
    assert math.isclose(result[3], 0.0)
    assert math.isclose(result[6], 500.0)


def test_diameter_is_mean_of_bbox_dimensions():
    result = calculate_ball_geometry(
        170.0, 160.0, 150.0, 145.0, 170.0, 175.0, FOCAL_PX
    )
    assert result is not None
    assert result[0:3] == (20.0, 30.0, 25.0)
    assert result[3] > 0.0


def test_rejects_invalid_tiny_and_distorted_boxes():
    assert calculate_ball_geometry(
        0.0, 0.0, 10.0, 10.0, 9.0, 20.0, FOCAL_PX
    ) is None
    assert calculate_ball_geometry(
        0.0, 0.0, 10.0, 10.0, 12.0, 12.0, FOCAL_PX
    ) is None
    assert calculate_ball_geometry(
        0.0, 0.0, 0.0, 0.0, 20.0, 5.0, FOCAL_PX
    ) is None


def test_ground_plane_recovers_one_metre_calibration_point():
    focal = 176.305970
    cy = 160.0 + focal * (180.0 - 40.0) / 1000.0
    result = calculate_ground_plane_geometry(
        159.571429, cy, focal, focal,
        180.0, 40.0, 159.571429, 160.0,
    )
    assert result is not None
    assert math.isclose(result[0], 0.0, abs_tol=1e-9)
    assert math.isclose(result[1], 1000.0, rel_tol=1e-9)


def test_ground_plane_rejects_ray_above_horizon():
    assert calculate_ground_plane_geometry(
        160.0, 150.0, 176.0, 176.0,
        180.0, 40.0, 160.0, 160.0,
    ) is None


def test_weighted_fusion_and_fallbacks():
    ground = (100.0, 1000.0, math.hypot(100.0, 1000.0))
    size = (200.0, 1200.0, math.hypot(200.0, 1200.0))
    fused = fuse_ground_and_size(ground, size, 0.8, 0.2)
    assert fused is not None
    assert math.isclose(fused[0], 120.0)
    assert math.isclose(fused[1], 1040.0)
    assert fuse_ground_and_size(None, size, 0.8, 0.2) == size
