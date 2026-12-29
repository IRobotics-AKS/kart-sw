"""Native kart/controller integration; run with control on PYTHONPATH."""
import tempfile
from pathlib import Path
import unittest

try:
    from sim.pursuit_demo import PursuitDemo, load_lap
    from sim.track_world import TRACK, surveyed_route
except ModuleNotFoundError as error:
    if error.name != 'control':
        raise
    PursuitDemo = None


@unittest.skipIf(PursuitDemo is None, 'Native demo requires the shared control package')
class PursuitDemoTests(unittest.TestCase):
    def test_two_surveyed_track_laps_and_reset(self):
        route, start = surveyed_route()
        demo = PursuitDemo(route, track_path=TRACK, start_pose=start)
        while demo.data.time < 330:
            demo.step()
        self.assertGreaterEqual(demo.laps, 2)
        self.assertLess(demo.max_error_m, 1.0)
        self.assertGreater(demo.data.qpos[7], 100, 'Rear axle must actually turn')
        demo.reset()
        self.assertEqual(demo.data.time, 0)
        self.assertEqual(demo.laps, 0)
        self.assertTrue((demo.data.ctrl == 0).all())
        self.assertAlmostEqual(demo.data.qpos[0], start[0])
        self.assertAlmostEqual(demo.data.qpos[1], start[1])
        demo.step()
        self.assertGreater(demo.data.ctrl[demo.drive], 0)
        # Emulate the passive viewer's reset while the Python loop is running.
        import mujoco
        mujoco.mj_resetData(demo.model, demo.data)
        demo.step()
        self.assertLess(demo.data.time, 0.01)
        self.assertEqual(demo.laps, 0)
        self.assertGreater(demo.data.ctrl[demo.drive], 0)

    def test_open_route_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'route.csv'
            path.write_text('x_m,y_m,speed_mps\n0,0,3\n10,0,3\n10,10,3\n')
            with self.assertRaisesRegex(ValueError, 'repeat its first point'):
                load_lap(path)


if __name__ == '__main__':
    unittest.main()
