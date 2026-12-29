"""Obstacle extraction, checked on synthetic label images without ROS, PyTorch, or the simulator."""

import numpy as np
import pytest

from perception.algorithms import obstacles as obstacles_module
from perception.algorithms.boundaries import CameraModel, project_to_ground
from perception.algorithms.labels import IGNORE, OBJECT, OFF_TRACK, TRACK
from perception.algorithms.obstacles import connected_components, extract_obstacles

W, H = 320, 240
FRONT = CameraModel.from_fovy_and_pose(W, H, 55.0, (0.05, 0.0, 0.75), 0.0, 6.0)


def scene():
    label = np.full((H, W), OFF_TRACK, np.uint8)
    label[120:, 60:260] = TRACK
    return label


def test_components_join_diagonal_pixels_and_separate_blobs():
    mask = np.zeros((6, 6), bool)
    mask[0, 0] = mask[1, 1] = True
    mask[5, 5] = True
    labels, count = connected_components(mask)
    assert count == 2
    fallback, count2 = obstacles_module._components_bfs(mask)
    assert count2 == 2
    assert np.array_equal(labels > 0, fallback > 0)


def test_numpy_fallback_matches_scipy(monkeypatch):
    label = scene()
    label[150:170, 100:120] = OBJECT
    label[180:190, 200:215] = OBJECT
    with_scipy = extract_obstacles(label, FRONT)
    monkeypatch.setattr(obstacles_module, "_ndimage", None)
    without = extract_obstacles(label, FRONT)
    assert len(with_scipy) == len(without) == 2
    for a, b in zip(with_scipy, without):
        assert (a.x_m, a.y_m, a.pixel_count) == pytest.approx((b.x_m, b.y_m, b.pixel_count))


def test_small_blobs_below_min_pixels_are_dropped():
    label = scene()
    label[150:153, 100:103] = OBJECT
    label[170:180, 200:210] = OBJECT
    obs = extract_obstacles(label, FRONT, min_pixels=25)
    assert len(obs) == 1
    assert obs[0].pixel_count == 100


def test_kart_ignore_pixels_never_become_obstacles():
    label = scene()
    label[200:, :] = IGNORE
    assert extract_obstacles(label, FRONT) == []
    label[200:, :] = OBJECT
    assert len(extract_obstacles(label, FRONT)) == 1
    label[200:, :] = IGNORE
    assert extract_obstacles(label, FRONT) == []


def test_ground_plane_position_matches_the_bottom_centre():
    label = scene()
    label[150:171, 140:161] = OBJECT
    obs = extract_obstacles(label, FRONT)
    assert len(obs) == 1
    o = obs[0]
    assert o.source == "ground_plane"
    assert o.bbox_uv == (140, 150, 160, 170)
    hit, rng = project_to_ground(FRONT, 150.0, 170.0)
    assert (o.x_m, o.y_m, o.z_m) == pytest.approx(tuple(hit))
    assert o.distance_m == pytest.approx(float(rng))
    assert o.y_m == pytest.approx(0.0, abs=0.15)
    assert o.width_m > 0.0 and o.height_m > 0.0


def test_blob_above_the_horizon_is_dropped():
    label = np.full((H, W), OFF_TRACK, np.uint8)
    label[0:10, 0:10] = OBJECT
    assert extract_obstacles(label, FRONT) == []


def test_depth_override_places_the_blob_along_its_ray():
    label = scene()
    label[150:171, 140:161] = OBJECT
    depth = np.full((H, W), np.nan)
    depth[150:171, 140:161] = 5.0
    depth[160, 150] = 0.0
    obs = extract_obstacles(label, FRONT, depth_m=depth)
    assert len(obs) == 1
    o = obs[0]
    assert o.source == "depth"
    p_cam = np.array([(150.0 - FRONT.cx) / FRONT.fx * 5.0, (160.0 - FRONT.cy) / FRONT.fy * 5.0, 5.0])
    expected = FRONT.cam_pos_m + FRONT.cam_rot @ p_cam
    assert (o.x_m, o.y_m, o.z_m) == pytest.approx(tuple(expected))
    assert o.width_m == pytest.approx(21 / FRONT.fx * 5.0)
    assert o.height_m == pytest.approx(21 / FRONT.fy * 5.0)


def test_blob_without_valid_depth_falls_back_to_the_ground():
    label = scene()
    label[150:171, 140:161] = OBJECT
    depth = np.full((H, W), np.nan)
    obs = extract_obstacles(label, FRONT, depth_m=depth)
    assert len(obs) == 1 and obs[0].source == "ground_plane"


def test_depth_must_match_the_label_shape():
    with pytest.raises(ValueError, match="depth shape"):
        extract_obstacles(scene(), FRONT, depth_m=np.ones((10, 10)))


def test_obstacles_beyond_max_range_are_dropped():
    label = scene()
    label[122:130, 150:160] = OBJECT
    assert len(extract_obstacles(label, FRONT, max_range_m=100.0)) == 1
    assert extract_obstacles(label, FRONT, max_range_m=3.0) == []
