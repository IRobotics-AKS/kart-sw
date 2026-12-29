"""Track generator and world tests.

Run with either unittest or pytest from the repository root:

    PYTHONPATH=simulation/src python3 -m unittest simulation/tests/test_tracks.py -v
    PYTHONPATH=simulation/src python3 -m pytest simulation/tests/test_tracks.py -v
"""
import math
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np

from sim.tracks import EDGE_STYLES, Params, Track, check, generate, world

SEEDS = range(20)


class TrackGeneratorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tracks = [generate(s, obstacles=4, moving=1) for s in SEEDS]

    def test_same_seed_same_track(self):
        a, b = generate(11, obstacles=3, moving=1), generate(11, obstacles=3, moving=1)
        self.assertTrue(np.array_equal(a.centre, b.centre))
        self.assertEqual(a.sections, b.sections)
        self.assertEqual(a.obstacles, b.obstacles)
        self.assertFalse(np.array_equal(a.centre[:10], generate(12).centre[:10]))

    def test_tracks_are_valid_and_realistic(self):
        p = Params()
        for t in self.tracks:
            self.assertEqual(check(t, p), [], t.seed)
            self.assertGreaterEqual(t.length, p.length[0] - 1)
            self.assertLessEqual(t.length, p.length[1] + 1)
            radius = 1 / np.maximum(np.abs(t.curvature), 1e-9)
            self.assertGreaterEqual(radius.min(), p.min_radius)
            self.assertGreaterEqual(t.width.min(), p.width[0])
            self.assertLessEqual(t.width.max(), p.width[1])

    def test_start_pose_on_track_behind_line(self):
        for t in self.tracks:
            x, y, yaw = t.start_pose
            self.assertLess(np.hypot(*(t.centre[t.index_at(-3.0)] - [x, y])), 1e-6)
            self.assertLess(abs(math.remainder(yaw - t.heading[0], 2 * math.pi)), 0.2)

    def test_sections_cover_the_lap(self):
        for t in self.tracks:
            self.assertEqual(t.sections[0].s0, 0)
            self.assertLess(abs(t.sections[-1].s1 - t.length), 1e-6)
            for a, b in zip(t.sections, t.sections[1:]):
                self.assertEqual(a.s1, b.s0)

    def test_obstacles_on_the_surface(self):
        for t in self.tracks:
            self.assertEqual(len(t.obstacles), 4)
            self.assertEqual(sum(o.moving for o in t.obstacles), 1)
            for o in t.obstacles:
                j = int(np.argmin(np.hypot(*(t.centre - [o.x, o.y]).T)))
                u = float(np.dot([o.x, o.y] - t.centre[j], t.normal[j]))
                reach = o.amplitude + 0.2
                self.assertLess(-t.half_right[j], u - reach)
                self.assertLess(u + reach, t.half_left[j])
                self.assertGreaterEqual(min(t.s[j], t.length - t.s[j]), 20)

    def test_obstacle_zone_is_a_passable_slalom(self):
        for t in self.tracks:
            s = sorted(t.s[int(np.argmin(np.hypot(*(t.centre - [o.x, o.y]).T)))] for o in t.obstacles)
            gaps = np.diff(s)
            self.assertTrue(((gaps > 5) & (gaps < 11)).all(), (t.seed, gaps))
            for o in t.obstacles:
                if o.moving:
                    continue
                j = int(np.argmin(np.hypot(*(t.centre - [o.x, o.y]).T)))
                u = float(np.dot([o.x, o.y] - t.centre[j], t.normal[j]))
                free = max(t.half_left[j] - u, u + t.half_right[j]) - 0.3
                self.assertGreaterEqual(free, 2.0, (t.seed, free))       # the kart (about 1.4 m) fits past

    def test_both_layouts_and_spread_obstacles(self):
        for layout in ("kart", "flowing"):
            t = generate(4, layout=layout, obstacles=3, zone=False)
            self.assertEqual(check(t), [])
            s = sorted(t.s[int(np.argmin(np.hypot(*(t.centre - [o.x, o.y]).T)))] for o in t.obstacles)
            self.assertTrue((np.diff(s) > 14).all())

    def test_json_round_trip(self):
        t = generate(3, obstacles=2, moving=1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.json"
            t.save(path)
            u = Track.load(path)
        self.assertTrue(np.allclose(t.centre, u.centre, atol=1e-4))
        self.assertEqual(t.sections, u.sections)
        self.assertEqual(t.obstacles, u.obstacles)
        np.testing.assert_allclose(u.start_pose, t.start_pose)

    def test_world_compiles_for_every_edge_style(self):
        for edges in ("mixed",) + EDGE_STYLES:
            with self.subTest(edges=edges):
                model, _ = world.compile(generate(5, edges=edges, obstacles=2))
                self.assertGreater(model.body("chassis").id, 0)
                self.assertGreaterEqual(model.geom("track_surface").id, 0)

    def test_kart_settles_at_start(self):
        t = generate(8)
        model, data = world.compile(t)
        for _ in range(int(1.0 / model.opt.timestep)):
            mujoco.mj_step(model, data)
        x, y, _ = t.start_pose
        pos = data.body("chassis").xpos
        self.assertLess(np.hypot(pos[0] - x, pos[1] - y), 0.05)
        self.assertGreater(pos[2], 0.05)
        self.assertLess(pos[2], 0.3)
        self.assertLess(np.linalg.norm(data.qvel[:3]), 0.05)

    def test_barriers_and_obstacles_collide_markings_do_not(self):
        model, _ = world.compile(generate(4, edges="plastic", obstacles=3))
        floor = model.geom("floor")
        for g in range(model.ngeom):
            name = model.geom(g).name
            if name in ("track_surface", "start_line", "grass"):
                self.assertEqual(model.geom_contype[g], 0)
                self.assertEqual(model.geom_conaffinity[g], 0)
        plastic = [g for g in range(model.ngeom)
                   if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and model.geom_bodyid[g] == 0
                   and math.isclose(model.geom_size[g][0], 0.6, rel_tol=1e-6)]
        self.assertTrue(plastic)
        self.assertTrue(all(model.geom_contype[g] == floor.contype[0] for g in plastic))

    def test_moving_obstacle_moves(self):
        model, data = world.compile(generate(6, obstacles=1, moving=1))
        body = next(b for b in range(model.nbody) if model.body(b).name.startswith("obstacle"))
        m = model.body_mocapid[body]
        world.update(model, data)
        p0 = data.mocap_pos[m].copy()
        data.time = 1.3
        world.update(model, data)
        self.assertGreater(np.linalg.norm(data.mocap_pos[m] - p0), 0.05)


if __name__ == "__main__":
    unittest.main()
