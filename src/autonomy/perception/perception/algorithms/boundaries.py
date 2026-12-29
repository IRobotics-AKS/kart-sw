"""Track boundary pixels in a label image, projected onto the ground in base_link.

No ROS, simulation, or driver imports, per the package README and enforced by
`tools/check_scaffold.py`. A `CameraModel` is built by the caller from
`sensor_msgs/CameraInfo` plus TF, or from the simulator's camera specs.

WHAT THIS DOES
--------------
`extract_boundary_pixels` finds the sub-pixel midpoints where a `TRACK` pixel
sits next to an `OFF_TRACK` pixel. `extract_boundary_points` turns those
pixels into rays, intersects each ray with the ground, and returns the (x, y)
points in `base_link`, which is what `perception/track_boundaries` is meant to
carry as timestamped observations. Merging observations over time is planning's
job, not this module's.

CONVENTIONS
-----------
`base_link` follows REP-103: X forward, Y left, Z up, origin on the ground
under the rear axle. The camera uses the optical convention: x right, y down,
z forward. `cam_rot` rotates optical-frame vectors into `base_link`.

Pixel coordinates (u, v) are column and row indices of pixel centres, so the
centre of the top-left pixel is (0, 0) and a boundary halfway between columns 4
and 5 is u = 4.5. The principal point of a centred image is therefore
((width - 1) / 2, (height - 1) / 2). ROS `CameraInfo` puts the centre of the
top-left pixel at (0.5, 0.5), so `cx = CameraInfo.k[2] - 0.5` and
`cy = CameraInfo.k[5] - 0.5`.

GROUND PLANE AND TILT
---------------------
The ground is the plane z = 0 of a gravity-aligned frame that shares the
`base_link` origin and yaw. When the kart is level, that is the `base_link`
xy-plane. When it is pitched or rolled, `roll_rad` and `pitch_rad` describe
the tilt of `base_link` relative to level, REP-103 signs: positive pitch is
nose down, positive roll is right side down. The returned (x, y) are always the
`base_link` coordinates of the point where the ray meets the ground, so on a
tilted kart they lie on the tilted ground plane rather than on z = 0 of
`base_link`.

Assuming a flat ground is an approximation: it fails on kerbs, slopes and for
anything that is not on the ground.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from perception.algorithms.labels import IGNORE, OFF_TRACK, TRACK


@dataclass(frozen=True)
class CameraModel:
    """Pinhole intrinsics and the camera pose in base_link.

    `width`, `height`, `fx`, `fy`, `cx`, and `cy` are in pixels.
    `cam_pos_m` is (3,) in metres. `cam_rot` is the 3x3 rotation from the
    optical frame (x right, y down, z forward) to `base_link`.
    """

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    cam_pos_m: np.ndarray
    cam_rot: np.ndarray

    def __post_init__(self) -> None:
        object.__setattr__(self, "cam_pos_m", np.asarray(self.cam_pos_m, dtype=float).reshape(3))
        object.__setattr__(self, "cam_rot", np.asarray(self.cam_rot, dtype=float).reshape(3, 3))
        if self.width <= 0 or self.height <= 0:
            raise ValueError("width and height must be positive")
        if not (self.fx > 0.0 and self.fy > 0.0):
            raise ValueError("fx and fy must be positive")

    @classmethod
    def from_fovy_and_pose(cls, width: int, height: int, fovy_deg: float, pos_m,
                           yaw_deg: float = 0.0, pitch_deg: float = 0.0,
                           cam_rot: np.ndarray | None = None) -> "CameraModel":
        """Build from a vertical field of view and a mounting pose.

        Square pixels, centred principal point. `yaw_deg` is positive turned
        left and `pitch_deg` is positive tilted down, the convention of
        `simulation/src/sim/cameras.py`. Pass `cam_rot` instead to supply the
        optical-to-base_link rotation directly, for example from TF.
        """
        f = height / 2.0 / math.tan(math.radians(fovy_deg) / 2.0)
        if cam_rot is None:
            cam_rot = optical_rotation(yaw_deg, pitch_deg)
        return cls(width=int(width), height=int(height), fx=f, fy=f,
                   cx=(width - 1) / 2.0, cy=(height - 1) / 2.0,
                   cam_pos_m=np.asarray(pos_m, dtype=float), cam_rot=cam_rot)

    def scaled_to(self, width: int, height: int) -> "CameraModel":
        """The same camera describing an image resized to (width, height)."""
        sx, sy = width / self.width, height / self.height
        return CameraModel(width, height, self.fx * sx, self.fy * sy,
                           (self.cx + 0.5) * sx - 0.5, (self.cy + 0.5) * sy - 0.5,
                           self.cam_pos_m, self.cam_rot)

    def pixel_rays(self, u, v) -> np.ndarray:
        """Unit ray directions in base_link for pixel coordinates (u, v)."""
        u = np.asarray(u, dtype=float)
        v = np.asarray(v, dtype=float)
        rays = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u)], -1)
        rays = rays @ self.cam_rot.T
        return rays / np.linalg.norm(rays, axis=-1, keepdims=True)


def optical_rotation(yaw_deg: float, pitch_deg: float) -> np.ndarray:
    """Optical-to-base_link rotation for a camera yawed left and pitched down."""
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    fwd = np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])
    right = np.array([math.sin(y), -math.cos(y), 0.0])
    down = np.cross(fwd, right)
    return np.column_stack([right, down, fwd])


def level_up_in_base(roll_rad: float = 0.0, pitch_rad: float = 0.0) -> np.ndarray:
    """The gravity up direction expressed in base_link, for a tilted kart.

    base_link relative to the level frame is Ry(pitch) Rx(roll), so up in
    base_link is the third row of that rotation.
    """
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    return np.array([-sp, cp * sr, cp * cr])


def project_to_ground(camera: CameraModel, u, v, max_range_m: float = 20.0,
                      roll_rad: float = 0.0, pitch_rad: float = 0.0):
    """Intersect pixel rays with the ground.

    Returns (points_m, ranges_m): points_m (..., 3) in base_link metres and
    ranges_m (...), the horizontal distance in metres from the camera to the
    hit. Both are NaN where the ray does not meet the ground in front of the
    camera within `max_range_m`.
    """
    u = np.asarray(u, dtype=float)
    v = np.asarray(v, dtype=float)
    d = camera.pixel_rays(u, v)
    up = level_up_in_base(roll_rad, pitch_rad)
    height_m = float(camera.cam_pos_m @ up)
    denom = d @ up
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(denom < -1e-9, -height_m / denom, np.nan)
    hit = camera.cam_pos_m + d * t[..., None]
    rel = hit - camera.cam_pos_m
    vertical = (rel @ up)[..., None] * up
    rng_m = np.linalg.norm(rel - vertical, axis=-1)
    bad = ~np.isfinite(t) | (t <= 0.0) | ~(rng_m <= max_range_m)
    hit = np.where(bad[..., None], np.nan, hit)
    rng_m = np.where(bad, np.nan, rng_m)
    return hit, rng_m


def _dilate(mask: np.ndarray) -> np.ndarray:
    """8-connected dilation by one pixel."""
    p = np.pad(mask, 1, constant_values=False)
    out = np.zeros_like(mask)
    for dv in range(3):
        for du in range(3):
            out |= p[dv:dv + mask.shape[0], du:du + mask.shape[1]]
    return out


def extract_boundary_pixels(label: np.ndarray) -> np.ndarray:
    """(N, 2) sub-pixel (v, u) midpoints where TRACK meets OFF_TRACK.

    Horizontal and vertical neighbours are both checked. A pair is skipped if
    either pixel is, or is 8-adjacent to, an IGNORE pixel, so the edge of the
    kart body never becomes a track edge.
    """
    label = np.asarray(label)
    if label.ndim != 2:
        raise ValueError(f"expected a (H, W) label image, got shape {label.shape}")
    blocked = _dilate(label == IGNORE)
    pts = []
    # Vertical neighbours: rows r and r + 1.
    a, b = label[:-1, :], label[1:, :]
    hit = ((a == TRACK) & (b == OFF_TRACK)) | ((a == OFF_TRACK) & (b == TRACK))
    hit &= ~blocked[:-1, :] & ~blocked[1:, :]
    va, ua = np.nonzero(hit)
    pts.append(np.stack([va + 0.5, ua.astype(float)], -1))
    # Horizontal neighbours: columns c and c + 1.
    a, b = label[:, :-1], label[:, 1:]
    hit = ((a == TRACK) & (b == OFF_TRACK)) | ((a == OFF_TRACK) & (b == TRACK))
    hit &= ~blocked[:, :-1] & ~blocked[:, 1:]
    va, ua = np.nonzero(hit)
    pts.append(np.stack([va.astype(float), ua + 0.5], -1))
    return np.concatenate(pts)


@dataclass(frozen=True)
class BoundaryObservation:
    """Track boundary points seen in one label image.

    `points_m` is (N, 2) (x, y) in base_link metres, `ranges_m` is (N,)
    horizontal distance in metres from the camera, and `pixels_uv` is (N, 2)
    the (v, u) pixel midpoint each came from. Points whose ray missed the
    ground are dropped.
    """

    points_m: np.ndarray
    ranges_m: np.ndarray
    pixels_uv: np.ndarray

    def __len__(self) -> int:
        return len(self.points_m)


def extract_boundary_points(label: np.ndarray, camera: CameraModel, max_range_m: float = 20.0,
                            roll_rad: float = 0.0, pitch_rad: float = 0.0) -> BoundaryObservation:
    """Track boundary points in base_link from one label image."""
    pix = extract_boundary_pixels(label)
    hit, rng_m = project_to_ground(camera, pix[:, 1], pix[:, 0], max_range_m, roll_rad, pitch_rad)
    ok = np.isfinite(hit).all(-1)
    return BoundaryObservation(points_m=hit[ok][:, :2], ranges_m=rng_m[ok], pixels_uv=pix[ok])
