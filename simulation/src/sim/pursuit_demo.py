"""Simulation-only Dreamer lap demo using the shared pure-pursuit algorithm.

Feedback is explicitly ideal MuJoCo truth, in the MJCF world frame (metres,
X/Y ground plane, Z up). No estimator or ROS graph is involved. The demo's
proportional speed loop drives the model's axle-torque actuator; its tuning
and the MJCF's existing limits are not physical kart calibration.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from control.algorithms.pure_pursuit import Pose, TrackerConfig, nearest_index, track
from control.algorithms.route import load_route_csv
from sim.simulator import MODEL
from sim.track_world import TRACK, add_track, surveyed_route


def load_lap(path):
    route = load_route_csv(path)
    if math.hypot(route[-1].x_m - route[0].x_m,
                  route[-1].y_m - route[0].y_m) > 0.01:
        raise ValueError("Lap route must repeat its first point at the end")
    route = route[:-1]
    if len(route) < 3:
        raise ValueError("Lap route needs at least three distinct points")
    for a, b in zip(route, route[1:] + route[:1]):
        if math.hypot(b.x_m - a.x_m, b.y_m - a.y_m) < 1e-6:
            raise ValueError("Lap route contains consecutive duplicate points")
    return route


class PursuitDemo:
    def __init__(self, route, model_path=MODEL, track_path=None, start_pose=None):
        self.start_pose = start_pose
        self.route = route
        # Reuse the committed kart unchanged; decorate only this demo's world.
        model_path = Path(model_path).resolve()
        xml = ET.parse(model_path)
        root = xml.getroot()
        compiler = root.find('compiler')
        compiler.set('meshdir', str(model_path.parent / compiler.get('meshdir', '.')))
        if track_path is not None:
            add_track(root, track_path)
        world = root.find('worldbody')
        for a, b in zip(route, route[1:] + route[:1]):
            ET.SubElement(world, 'geom', type='capsule',
                          fromto=f'{a.x_m} {a.y_m} 0.015 {b.x_m} {b.y_m} 0.015',
                          size='0.025', rgba='1 0.8 0.05 1', contype='0', conaffinity='0')
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        self.chassis = self.model.body('chassis').id
        self.steer = self.model.actuator('steer').id
        self.drive = self.model.actuator('drive').id
        self.brake = self.model.actuator('brake').id
        # Geometry and steering range come from the merged MJCF, not hardware guesses.
        wheelbase = float(self.model.body('front_left_knuckle').pos[0])
        self.config = TrackerConfig(wheelbase, float(self.model.actuator_ctrlrange[self.steer, 1]),
                                    2.0, 5.0, 0.4, 5.0, 2.0)
        self.laps = 0
        self.max_error_m = 0.0
        self._progress = 0
        self._near = 0
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        a, b = self.route[:2]
        x, y, yaw = self.start_pose or (a.x_m, a.y_m, math.atan2(b.y_m - a.y_m, b.x_m - a.x_m))
        addr = self.model.joint('chassis_free').qposadr[0]
        self.data.qpos[addr:addr + 2] = [x, y]
        self.data.qpos[addr + 3:addr + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        mujoco.mj_forward(self.model, self.data)
        self.laps = self._progress = self._near = 0
        self.max_error_m = 0.0
        self._next_control = 0.0
        self._last_time = 0.0

    def step(self):
        # The passive viewer can reset MuJoCo state. Restore the route start and
        # controller epoch too, instead of retaining pre-reset commands/timing.
        if self.data.time < self._last_time:
            self.reset()
        if self.data.time + 1e-9 >= self._next_control:
            self._control()
            self._next_control = float(self.data.time) + 0.02
        mujoco.mj_step(self.model, self.data)
        self._last_time = float(self.data.time)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("MuJoCo produced non-finite state")

    def _control(self):
        rotation = self.data.xmat[self.chassis].reshape(3, 3)
        x, y, _ = self.data.xpos[self.chassis]
        pose = Pose(float(x), float(y), math.atan2(rotation[1, 0], rotation[0, 0]))
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY,
                                self.chassis, velocity, 0)
        speed = float(np.dot(velocity[3:], rotation[:, 0]))
        near = nearest_index(pose, self.route)
        delta = (near - self._near + len(self.route) // 2) % len(self.route) - len(self.route) // 2
        self._progress += delta
        self._near = near
        self.laps = max(0, self._progress // len(self.route))
        # The shared tracker handles open routes. The demo explicitly supplies a
        # full forward lap plus its closing point, including across the seam.
        lap = self.route[near:] + self.route[:near + 1]
        result = track(pose, abs(speed), lap, self.config)
        if not result.valid:
            self.data.ctrl[:] = 0
            raise RuntimeError(f'Pure pursuit refused tracking: {result.reason}')
        self.max_error_m = max(self.max_error_m, abs(result.cross_track_error_m))
        self.data.ctrl[self.steer] = result.steering_rad
        # Simulation-only P speed loop: 15 Nm per m/s error, clipped to the
        # existing model's axle torque range. Negative torque is model regen.
        self.data.ctrl[self.drive] = np.clip(15.0 * (result.speed_mps - speed),
                                            *self.model.actuator_ctrlrange[self.drive])
        self.data.ctrl[self.brake] = 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--track', type=Path, default=TRACK, help='surveyed track MJCF')
    parser.add_argument('--route', type=Path,
                        help='closed CSV: x_m,y_m,speed_mps in the MJCF world frame')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--duration', type=float, default=None, help='simulation seconds; default unlimited viewer / 60 headless')
    args = parser.parse_args()
    duration = args.duration if args.duration is not None else (60.0 if args.headless else math.inf)
    if duration <= 0 or (args.duration is not None and not math.isfinite(duration)):
        parser.error('--duration must be finite and positive')
    try:
        route, start_pose = surveyed_route(args.track)
        if args.route:
            route, start_pose = load_lap(args.route), None
        demo = PursuitDemo(route, track_path=args.track, start_pose=start_pose)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print('SIMULATION DEMO: ideal MuJoCo truth feedback; model-only P speed loop; no ROS or hardware.', flush=True)
    viewer = None
    if not args.headless:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(demo.model, demo.data)
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = demo.chassis
        viewer.cam.distance = 9
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -35
        viewer.opt.geomgroup[3] = 0
    started = time.monotonic()
    next_frame = 0.0
    last_laps = 0
    try:
        while demo.data.time < duration and (viewer is None or viewer.is_running()):
            before_step = float(demo.data.time)
            reset_pending = before_step < demo._last_time
            demo.step()
            if reset_pending:
                started = time.monotonic() - demo.data.time
                next_frame = 0.0
                last_laps = 0
            if demo.laps != last_laps:
                print(f'Lap {demo.laps}: t={demo.data.time:.1f}s, max cross-track error={demo.max_error_m:.3f}m', flush=True)
                last_laps = demo.laps
            if viewer is not None and demo.data.time >= next_frame:
                viewer.sync()
                next_frame = float(demo.data.time) + 1 / 60
                time.sleep(max(0.0, started + demo.data.time - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        demo.data.ctrl[:] = 0
        if viewer is not None:
            viewer.close()
    print(f'Simulated {demo.data.time:.2f}s; laps={demo.laps}; max cross-track error={demo.max_error_m:.3f}m', flush=True)


if __name__ == '__main__':
    main()
