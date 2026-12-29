"""Obstacle blobs in a label image, located in base_link.

No ROS, simulation, or driver imports, per the package README and enforced by
`tools/check_scaffold.py`.

WHAT THIS DOES
--------------
`extract_obstacles` finds connected components of `OBJECT` pixels, drops
blobs smaller than `min_pixels`, and estimates where each blob is in
`base_link`. `IGNORE` pixels, which is what the kart body is marked as by the
self mask, are never part of a blob.

TWO WAYS TO GET A 3D POSITION
----------------------------
With an aligned depth map in metres (the front stereo camera), the blob's
median valid depth is taken as the optical-axis depth Z, and the blob's
centroid pixel is unprojected at that Z. `source` is `"depth"`.

Without depth, the blob is assumed to stand on the ground, and its bottom-centre
pixel, the middle of its lowest row, is projected onto the ground plane.
`source` is `"ground_plane"`. This is wrong for anything not resting on the
ground, and inherits the flat-ground assumption of `boundaries.py`.

SIZES
-----
`width_m` and `height_m` are estimates in metres. With depth they are the pixel
bounding box scaled by depth / focal length. On the ground plane, width is the
ground distance between the two ends of the blob's lowest row, and height is
the pixel height scaled by the optical-axis distance to the hit. They are rough
sizes for planning, not survey measurements.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from perception.algorithms.boundaries import CameraModel, project_to_ground
from perception.algorithms.labels import OBJECT

try:
    from scipy import ndimage as _ndimage
except ImportError:  # pragma: no cover - fallback is tested directly
    _ndimage = None


@dataclass(frozen=True)
class ObstacleObservation:
    """One detected obstacle blob in base_link.

    Coordinates and dimensions are in metres. `distance_m` is horizontal
    distance from the camera in metres. `bbox_uv` is (u_min, v_min, u_max,
    v_max) inclusive in pixel indices. `source` is `"depth"` or
    `"ground_plane"`.
    """

    x_m: float
    y_m: float
    z_m: float
    width_m: float
    height_m: float
    distance_m: float
    pixel_count: int
    bbox_uv: tuple[int, int, int, int]
    source: str


def connected_components(mask: np.ndarray) -> tuple[np.ndarray, int]:
    """8-connected components of a boolean (H, W) mask: (int32 labels, count)."""
    mask = np.asarray(mask, dtype=bool)
    if _ndimage is not None:
        labels, count = _ndimage.label(mask, structure=np.ones((3, 3), dtype=int))
        return labels.astype(np.int32, copy=False), int(count)
    return _components_bfs(mask)


def _components_bfs(mask: np.ndarray) -> tuple[np.ndarray, int]:
    h, w = mask.shape
    labels = np.zeros((h, w), dtype=np.int32)
    count = 0
    for r in range(h):
        for c in range(w):
            if not mask[r, c] or labels[r, c]:
                continue
            count += 1
            labels[r, c] = count
            q = deque([(r, c)])
            while q:
                cr, cc = q.popleft()
                for nr in range(max(0, cr - 1), min(h, cr + 2)):
                    for nc in range(max(0, cc - 1), min(w, cc + 2)):
                        if mask[nr, nc] and not labels[nr, nc]:
                            labels[nr, nc] = count
                            q.append((nr, nc))
    return labels, count


def extract_obstacles(label: np.ndarray, camera: CameraModel, depth_m: np.ndarray | None = None,
                      min_pixels: int = 15, max_range_m: float = 20.0,
                      roll_rad: float = 0.0, pitch_rad: float = 0.0) -> list[ObstacleObservation]:
    """Detect obstacle blobs in a label image and locate them in base_link.

    `depth_m`, when given, must have the same (H, W) shape as `label`, with
    positive finite values in metres and NaN or <= 0 where depth is invalid.
    Results are ordered nearest first.
    """
    label = np.asarray(label)
    if label.ndim != 2:
        raise ValueError(f"expected a (H, W) label image, got shape {label.shape}")
    if depth_m is not None:
        depth_m = np.asarray(depth_m, dtype=float)
        if depth_m.shape != label.shape:
            raise ValueError(f"depth shape {depth_m.shape} does not match label shape {label.shape}")

    comps, count = connected_components(label == OBJECT)
    out: list[ObstacleObservation] = []
    for cid in range(1, count + 1):
        vs, us = np.nonzero(comps == cid)
        n = len(vs)
        if n < min_pixels:
            continue
        bbox = (int(us.min()), int(vs.min()), int(us.max()), int(vs.max()))
        obs = None
        if depth_m is not None:
            obs = _from_depth(camera, us, vs, depth_m[vs, us], n, bbox, max_range_m)
        if obs is None:
            obs = _from_ground(camera, us, vs, n, bbox, max_range_m, roll_rad, pitch_rad)
        if obs is not None:
            out.append(obs)

    out.sort(key=lambda o: o.distance_m)
    return out


def _from_depth(camera: CameraModel, us, vs, depths, n: int,
                bbox: tuple[int, int, int, int], max_range_m: float):
    valid = depths[np.isfinite(depths) & (depths > 0.0)]
    if len(valid) == 0:
        return None
    z_cam_m = float(np.median(valid))
    u_c, v_c = float(np.mean(us)), float(np.mean(vs))
    p_cam_m = np.array([(u_c - camera.cx) / camera.fx * z_cam_m,
                        (v_c - camera.cy) / camera.fy * z_cam_m, z_cam_m])
    p_m = camera.cam_pos_m + camera.cam_rot @ p_cam_m
    horiz_m = p_m - camera.cam_pos_m
    distance_m = float(np.hypot(horiz_m[0], horiz_m[1]))
    if distance_m > max_range_m:
        return None
    u_min, v_min, u_max, v_max = bbox
    width_m = (u_max - u_min + 1) / camera.fx * z_cam_m
    height_m = (v_max - v_min + 1) / camera.fy * z_cam_m
    return ObstacleObservation(float(p_m[0]), float(p_m[1]), float(p_m[2]),
                               float(width_m), float(height_m),
                               distance_m, int(n), bbox, "depth")


def _from_ground(camera: CameraModel, us, vs, n: int,
                 bbox: tuple[int, int, int, int], max_range_m: float,
                 roll_rad: float, pitch_rad: float):
    bottom = vs == vs.max()
    u_b = float(np.median(us[bottom]))
    v_b = float(vs.max())
    hit_m, rng_m = project_to_ground(camera, [u_b], [v_b], max_range_m, roll_rad, pitch_rad)
    if not np.isfinite(hit_m[0]).all():
        return None
    u_left, u_right = float(us[bottom].min()), float(us[bottom].max())
    ends_m, _ = project_to_ground(camera, [u_left - 0.5, u_right + 0.5], [v_b, v_b],
                                  np.inf, roll_rad, pitch_rad)
    width_m = float(np.linalg.norm(ends_m[1] - ends_m[0])) if np.isfinite(ends_m).all() else float("nan")
    u_min, v_min, u_max, v_max = bbox
    ray_len_m = float(np.linalg.norm(hit_m[0] - camera.cam_pos_m))
    ray = camera.pixel_rays(u_b, v_b)
    # Distance along the optical axis, so pixel height scales like depth.
    z_axis_m = ray_len_m * float(ray @ (camera.cam_rot @ np.array([0.0, 0.0, 1.0])))
    height_m = (v_max - v_min + 1) / camera.fy * z_axis_m
    p_m = hit_m[0]
    return ObstacleObservation(float(p_m[0]), float(p_m[1]), float(p_m[2]),
                               width_m, float(height_m),
                               float(rng_m[0]), int(n), bbox, "ground_plane")
