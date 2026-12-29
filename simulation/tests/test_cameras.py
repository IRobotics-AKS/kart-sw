"""Camera mounting, projection and labels. No rendering, so these run without a display."""
import importlib.util
import unittest

import mujoco
import numpy as np

from sim.cameras import (CAMERAS, IGNORE, OBJECT, OFF_TRACK, TrackMask, add_cameras, geom_kinds,
                         ground_points, pixel_rays, rotation)
from sim.tracks import generate, world

HAS_PIL = importlib.util.find_spec("PIL") is not None


class CameraTests(unittest.TestCase):
    def test_camera_poses_on_the_kart(self):
        track = generate(7, edges="cones")
        spec = world.build(track)
        add_cameras(spec)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_camlight(model, data)
        x0, y0, yaw = track.start_pose
        c, s = np.cos(yaw), np.sin(yaw)
        to_world = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        for name, (x, y, z, cam_yaw, pitch, _) in CAMERAS.items():
            i = model.camera(name).id
            np.testing.assert_allclose(data.cam_xpos[i], to_world @ [x, y, z] + [x0, y0, 0], atol=1e-6)
            np.testing.assert_allclose(data.cam_xmat[i].reshape(3, 3), to_world @ rotation(cam_yaw, pitch), atol=1e-6)
        kinds = geom_kinds(model)
        self.assertEqual(kinds[model.geom("nose").id], IGNORE)
        self.assertEqual(kinds[model.geom("track_surface").id], OFF_TRACK)
        self.assertTrue((kinds == OBJECT).any())

    def test_side_cameras_look_outward_and_down(self):
        self.assertGreater((-rotation(60, 25)[:, 2])[1], 0)
        self.assertLess((-rotation(60, 25)[:, 2])[2], 0)
        self.assertLess((-rotation(-60, 25)[:, 2])[1], 0)

    def test_ground_projection_of_the_image_centre(self):
        rays = pixel_rays(321, 241, 55.0)
        xy = ground_points(np.array([0.05, 0, 0.75]), rotation(0, 6), rays)
        np.testing.assert_allclose(xy[120, 160], [0.05 + 0.75 / np.tan(np.radians(6)), 0], atol=1e-6)
        self.assertTrue(np.isnan(xy[0]).all())                     # above the horizon

    @unittest.skipUnless(HAS_PIL, "pillow not installed")
    def test_track_mask_matches_the_edges(self):
        track = generate(3)
        on = TrackMask(track)
        self.assertTrue(on(track.centre).all())
        for side in (1, -1):
            self.assertGreater(on(track.offset_line(side, np.full(track.n, -0.1))).mean(), 0.99)
            self.assertLess(on(track.offset_line(side, np.full(track.n, 0.1))).mean(), 0.01)
        self.assertFalse(on(np.array([[np.nan, np.nan]]))[0])


if __name__ == "__main__":
    unittest.main()
