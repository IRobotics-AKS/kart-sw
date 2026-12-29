"""Boundary extraction and ground projection, checked on synthetic label images.

Runs without ROS, PyTorch, or the simulator.
"""

import math

import numpy as np
import pytest

from perception.algorithms.boundaries import (CameraModel, extract_boundary_pixels,
                                              extract_boundary_points, level_up_in_base,
                                              project_to_ground)
from perception.algorithms.labels import IGNORE, OBJECT, OFF_TRACK, TRACK

W, H = 320, 240
FRONT = CameraModel.from_fovy_and_pose(W, H, 55.0, (0.05, 0.0, 0.75), 0.0, 6.0)


def render_labels(camera, inside, roll_rad=0.0, pitch_rad=0.0):
    """Label every pixel by where its ray meets the ground: TRACK if inside(x, y)."""
    u, v = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
    hit, _ = project_to_ground(camera, u, v, np.inf, roll_rad, pitch_rad)
    label = np.full((camera.height, camera.width), OFF_TRACK, np.uint8)
    ok = np.isfinite(hit).all(-1)
    on = np.zeros(ok.shape, bool)
    on[ok] = inside(hit[..., 0][ok], hit[..., 1][ok])
    label[on] = TRACK
    return label


def test_from_fovy_centres_the_principal_point():
    assert FRONT.cx == pytest.approx((W - 1) / 2)
    assert FRONT.fy == pytest.approx(H / 2 / math.tan(math.radians(55.0) / 2))


def test_front_camera_looks_forward_and_down():
    fwd = FRONT.cam_rot @ np.array([0.0, 0.0, 1.0])
    assert fwd[0] > 0.9 and fwd[2] < 0.0 and fwd[1] == pytest.approx(0.0)
    right = FRONT.cam_rot @ np.array([1.0, 0.0, 0.0])
    assert right[1] == pytest.approx(-1.0)   # optical x (right) is base_link -Y


def test_scaled_camera_keeps_rays():
    small = FRONT.scaled_to(160, 120)
    assert np.allclose(FRONT.pixel_rays(FRONT.cx, FRONT.cy), small.pixel_rays(small.cx, small.cy))


def test_boundary_midpoints_sit_between_track_and_off_track():
    label = np.full((10, 10), OFF_TRACK, np.uint8)
    label[:, 4:7] = TRACK
    pix = extract_boundary_pixels(label)
    assert sorted(set(pix[:, 1])) == [3.5, 6.5]
    assert sorted(pix[:, 0]) == sorted(list(np.arange(10)) * 2)


def test_object_edges_are_not_track_boundaries():
    label = np.full((10, 10), OFF_TRACK, np.uint8)
    label[2:5, 2:5] = OBJECT
    assert len(extract_boundary_pixels(label)) == 0


def test_pixels_next_to_ignore_are_skipped():
    label = np.full((10, 10), OFF_TRACK, np.uint8)
    label[:, 5:] = TRACK
    before = len(extract_boundary_pixels(label))
    label[4, 6] = IGNORE
    pix = extract_boundary_pixels(label)
    assert len(pix) < before
    assert not np.any((np.abs(pix[:, 0] - 4) <= 1) & (np.abs(pix[:, 1] - 5.0) <= 1.5))


def test_diagonal_ignore_neighbour_is_skipped():
    label = np.full((10, 10), OFF_TRACK, np.uint8)
    label[:, 5:] = TRACK
    label[3, 6] = IGNORE
    pix = extract_boundary_pixels(label)
    rows = pix[pix[:, 1] == 4.5][:, 0]
    assert 4 not in rows and 2 not in rows and 0 in rows


def test_straight_track_edges_are_recovered_on_flat_ground():
    label = render_labels(FRONT, lambda x, y: np.abs(y) < 1.5)
    obs = extract_boundary_points(label, FRONT, max_range_m=12.0)
    assert len(obs) > 50
    err = np.abs(np.abs(obs.points_m[:, 1]) - 1.5)
    assert np.median(err) < 0.02 and np.all(err < 0.06)
    assert np.all(obs.points_m[:, 0] > 0.0)
    assert np.allclose(obs.ranges_m, np.hypot(*(obs.points_m - FRONT.cam_pos_m[:2]).T))


def test_side_camera_recovers_a_lateral_edge():
    left = CameraModel.from_fovy_and_pose(W, H, 54.0, (0.05, 0.30, 0.75), 60.0, 25.0)
    label = render_labels(left, lambda x, y: y < 2.0)
    obs = extract_boundary_points(label, left, max_range_m=8.0)
    assert len(obs) > 20
    assert np.median(np.abs(obs.points_m[:, 1] - 2.0)) < 0.02


def test_above_horizon_rays_are_dropped():
    hit, rng = project_to_ground(FRONT, [FRONT.cx, FRONT.cx], [FRONT.cy, 0.0], 100.0)
    assert np.isfinite(hit[0]).all()
    assert np.isnan(hit[1]).all() and np.isnan(rng[1])


def test_points_beyond_max_range_are_dropped():
    label = render_labels(FRONT, lambda x, y: np.abs(y) < 1.5)
    near = extract_boundary_points(label, FRONT, max_range_m=4.0)
    far = extract_boundary_points(label, FRONT, max_range_m=12.0)
    assert 0 < len(near) < len(far)
    assert np.all(near.ranges_m <= 4.0)


def test_level_up_is_up_when_untilted():
    assert np.allclose(level_up_in_base(0.0, 0.0), [0.0, 0.0, 1.0])


def test_nose_down_pitch_brings_the_ground_hit_closer():
    u, v = FRONT.cx, 200.0
    _, level = project_to_ground(FRONT, u, v)
    _, down = project_to_ground(FRONT, u, v, pitch_rad=math.radians(5.0))
    _, up = project_to_ground(FRONT, u, v, pitch_rad=math.radians(-5.0))
    assert down < level < up


def test_roll_moves_hits_sideways_in_the_right_direction():
    u, v = FRONT.cx + 60.0, 200.0
    level, _ = project_to_ground(FRONT, u, v)
    rolled, _ = project_to_ground(FRONT, u, v, roll_rad=math.radians(5.0))
    assert rolled[0] < level[0]


@pytest.mark.parametrize("roll,pitch", [(0.04, 0.0), (0.0, 0.05), (-0.03, -0.04), (0.03, 0.06)])
def test_tilt_compensation_recovers_the_true_edges(roll, pitch):
    label = render_labels(FRONT, lambda x, y: np.abs(y) < 1.5, roll, pitch)
    good = extract_boundary_points(label, FRONT, 10.0, roll, pitch)
    bad = extract_boundary_points(label, FRONT, 10.0)
    err_good = np.median(np.abs(np.abs(good.points_m[:, 1]) - 1.5))
    err_bad = np.median(np.abs(np.abs(bad.points_m[:, 1]) - 1.5))
    assert err_good < 0.03
    assert err_bad > 3 * err_good
