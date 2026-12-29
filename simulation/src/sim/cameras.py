"""The kart's three cameras in MuJoCo, with per-pixel labels.

Frames: kart = rear axle centre on the ground, x forward, y left, z up (metres).
Angles in degrees: yaw = turned left, pitch = tilted down. Positions are the
"crossbar" layout of the camera placement study (branch feat/camera-placement).
The fields of view are datasheet values. No lens distortion, blur or rolling shutter.

Labels: OFF_TRACK, TRACK (ground between the two track edges, including the paint and
the kerb overlap), OBJECT (cones, barriers, obstacles), and IGNORE (the kart itself).
"""
import math

import mujoco
import numpy as np

OFF_TRACK, TRACK, OBJECT, IGNORE = 0, 1, 2, 255
CLASSES = ("off_track", "track", "object")

# name: (x, y, z, yaw, pitch, vertical field of view)
CAMERAS = {
    "front": (0.05, 0.0, 0.75, 0.0, 6.0, 55.0),            # OAK-D S2
    "side_left": (0.05, 0.30, 0.75, 60.0, 25.0, 54.0),     # OAK-1 Lite
    "side_right": (0.05, -0.30, 0.75, -60.0, 25.0, 54.0),  # OAK-1 Lite
}
GROUND = {"trk_grass", "trk_asphalt", "trk_concrete", "trk_paint", "trk_kerb", "trk_checker"}


def rotation(yaw, pitch):
    """Camera-to-kart rotation in MuJoCo's camera axes (x right, y up, looking along -z)."""
    y, p = math.radians(yaw), math.radians(pitch)
    fwd = np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])
    right = np.array([math.sin(y), -math.cos(y), 0.0])
    return np.column_stack([right, np.cross(right, fwd), -fwd])


def quat(yaw, pitch):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, rotation(yaw, pitch).ravel())
    return q


def add_cameras(spec):
    """Mount the cameras on the chassis of a kart MjSpec (call before compiling)."""
    chassis = spec.body("chassis")
    for name, (x, y, z, yaw, pitch, fovy) in CAMERAS.items():
        chassis.add_camera(name=name, pos=[x, y, z - chassis.pos[2]],
                           quat=quat(yaw, pitch).tolist(), fovy=fovy)


def pixel_rays(width, height, fovy):
    """(height, width, 3) view directions in camera axes, through pixel centres."""
    f = height / 2 / math.tan(math.radians(fovy) / 2)
    u, v = np.meshgrid(np.arange(width) + 0.5 - width / 2, np.arange(height) + 0.5 - height / 2)
    return np.stack([u / f, -v / f, -np.ones_like(u)], -1)


def ground_points(cam_pos, cam_mat, rays, max_range=60.0):
    """World (x, y) where each ray meets the ground z = 0; NaN above the horizon or too far."""
    d = rays @ np.asarray(cam_mat).reshape(3, 3).T
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(d[..., 2] < -1e-6, -cam_pos[2] / d[..., 2], np.nan)
    xy = np.asarray(cam_pos)[:2] + d[..., :2] * t[..., None]
    far = ~(np.linalg.norm(xy - np.asarray(cam_pos)[:2], axis=-1) <= max_range)
    xy[far] = np.nan
    return xy


class TrackMask:
    """Is a ground point on the track? Looked up in a rasterised map of the surface."""

    def __init__(self, track, cell=0.02):
        from PIL import Image, ImageDraw
        self.cell = cell
        self.lo, hi = track.bounds(1.0)
        size = np.ceil((hi - self.lo) / cell).astype(int) + 1
        img = Image.new("1", tuple(int(v) for v in size))
        draw = ImageDraw.Draw(img)
        left, right = ((e - self.lo) / cell for e in (track.left_edge, track.right_edge))
        for i in range(track.n):
            j = (i + 1) % track.n
            draw.polygon([tuple(p) for p in (left[i], left[j], right[j], right[i])], fill=1)
        self.grid = np.array(img)

    def __call__(self, xy):
        ij = np.floor((np.nan_to_num(xy, nan=-1e6) - self.lo) / self.cell).astype(int)
        ok = ((ij >= 0) & (ij < self.grid.shape[::-1])).all(-1)
        out = np.zeros(xy.shape[:-1], bool)
        out[ok] = self.grid[ij[ok][:, 1], ij[ok][:, 0]]
        return out


def geom_kinds(model):
    """Per geom: OFF_TRACK for ground (split into on/off track per pixel), OBJECT or IGNORE."""
    chassis = model.body("chassis").rootid[0]
    kinds = np.full(model.ngeom, OBJECT, np.uint8)
    for g in range(model.ngeom):
        if model.body_rootid[model.geom_bodyid[g]] == chassis:
            kinds[g] = IGNORE
        elif model.geom_matid[g] >= 0 and model.material(model.geom_matid[g]).name in GROUND:
            kinds[g] = OFF_TRACK
    return kinds


class LabelledCameras:
    """Renders (rgb, label) for each camera. Use as a context manager."""

    def __init__(self, model, track, width=320, height=240):
        self.model, self.on_track = model, TrackMask(track)
        self.kinds = geom_kinds(model)
        self.renderer = mujoco.Renderer(model, height, width)
        # Segmentation is rendered without anti-aliasing: with offsamples > 0, blended
        # edge pixels can decode to segment ids that do not exist (IndexError).
        prev_samples = model.vis.quality.offsamples
        try:
            model.vis.quality.offsamples = 0
            self.seg_renderer = mujoco.Renderer(model, height, width)
        finally:
            model.vis.quality.offsamples = prev_samples
        self.seg_renderer.enable_segmentation_rendering()
        self.size = (width, height)

    def __enter__(self):
        return self

    def close(self):
        self.renderer.close()
        self.seg_renderer.close()

    def __exit__(self, *_):
        self.close()

    def render(self, data, name):
        r, cam = self.renderer, self.model.camera(name)
        r.update_scene(data, camera=name)
        rgb = r.render().copy()
        seg_r = self.seg_renderer
        seg_r.update_scene(data, camera=name)
        seg = seg_r.render().copy()
        geom = np.where(seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM, seg[..., 0], -1)
        label = np.where(geom >= 0, self.kinds[geom], OFF_TRACK).astype(np.uint8)   # -1 = sky
        rays = pixel_rays(*self.size, float(cam.fovy[0]))
        xy = ground_points(data.cam_xpos[cam.id], data.cam_xmat[cam.id], rays)
        ground = (geom >= 0) & (label == OFF_TRACK)
        label[ground & self.on_track(xy)] = TRACK
        return rgb, label
