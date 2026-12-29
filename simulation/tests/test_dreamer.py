import unittest

from sim.dreamer import DreamerSimulation
from sim.simulator import MODEL


class DreamerTests(unittest.TestCase):
    def make(self):
        return DreamerSimulation(str(MODEL), body='chassis', accel_noise_std=0.02,
                                 gyro_noise_std=0.001, seed=3)

    def test_motion_feedback_and_reset(self):
        sim = self.make()
        initial = sim.snapshot
        sim.set_controls(['steer', 'drive', 'brake'], [0.1, 10.0, 0.0])
        for _ in range(1000):
            sim.step()
        names, positions, velocities = sim.joint_feedback()
        self.assertGreater(sim.snapshot.position_m[0], 0.5)
        self.assertGreater(positions[names.index('front_left_steer')], 0.04)
        self.assertGreater(velocities[names.index('rear_axle_spin')], 1.0)
        sim.set_controls(['steer', 'drive', 'brake'], [0.0, 0.0, 1.0])
        sim.step()
        self.assertLess(sim.data.actuator_force[sim.model.actuator('brake').id], 0)
        sim.reset()
        self.assertEqual(sim.snapshot, initial)
        self.assertTrue((sim.data.ctrl == 0).all())

    def test_invalid_controls_are_atomic(self):
        sim = self.make()
        sim.set_controls(['steer', 'drive', 'brake'], [0.1, 10.0, 0.0])
        for values in ([0, 10, 2], [1, 10, 0], [0, float('nan'), 0], [0, 71, 0]):
            with self.assertRaises(ValueError):
                sim.set_controls(['steer', 'drive', 'brake'], values)
            self.assertEqual(tuple(sim.data.ctrl), (0.1, 10.0, 0.0))
        with self.assertRaises(ValueError):
            sim.set_efforts(['steer', 'drive', 'brake'], [0, 0, 0])
