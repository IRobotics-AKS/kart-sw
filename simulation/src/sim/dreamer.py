"""Dreamer actuator/sensor adapter; no policy, speed loop, or ROS dependency."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco

from sim.runtime import Simulation


class DreamerSimulation(Simulation):
    def _load_model(self, path):
        root = ET.parse(path).getroot()
        compiler = root.find('compiler')
        compiler.set('meshdir', str(Path(path).resolve().parent / compiler.get('meshdir', '.')))
        chassis = root.find(".//body[@name='chassis']")
        if chassis is None:
            raise ValueError('Dreamer requires chassis body')
        # Synthetic co-located IMU at the rear-axle body origin, NOT calibrated mounting.
        ET.SubElement(chassis, 'site', name='bridge_imu', pos='0 0 0', size='0.001')
        sensors = root.find('sensor')
        if sensors is None:
            sensors = ET.SubElement(root, 'sensor')
        ET.SubElement(sensors, 'accelerometer', name='imu_accel', site='bridge_imu')
        ET.SubElement(sensors, 'gyro', name='imu_gyro', site='bridge_imu')
        return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))

    def _actuators(self):
        expected = {'steer': ('front_left_steer', 'rad'),
                    'drive': ('rear_axle_spin', 'Nm'),
                    'brake': ('rear_axle_spin', 'normalized')}
        if self.model.nu != len(expected):
            raise ValueError('Dreamer requires exactly steer, drive, brake actuators')
        result = {}
        for name, (joint, unit) in expected.items():
            actuator = self.model.actuator(name)
            index = actuator.id
            low, high = map(float, actuator.ctrlrange)
            if (self.model.actuator_trntype[index] != mujoco.mjtTrn.mjTRN_JOINT
                    or self.model.actuator_trnid[index, 0] != self.model.joint(joint).id
                    or not self.model.actuator_ctrllimited[index]
                    or not all(map(math.isfinite, (low, high))) or not low <= 0 <= high or low >= high):
                raise ValueError(f'Invalid Dreamer actuator {name}')
            if (self.model.actuator_dyntype[index] != mujoco.mjtDyn.mjDYN_NONE
                    or tuple(self.model.actuator_gear[index]) != (1., 0., 0., 0., 0., 0.)):
                raise ValueError(f'Unsupported dynamics/gear for {name}')
            gain = self.model.actuator_gainprm[index]
            bias = self.model.actuator_biasprm[index]
            gain_type = self.model.actuator_gaintype[index]
            bias_type = self.model.actuator_biastype[index]
            if name == 'steer':
                valid = (gain_type == mujoco.mjtGain.mjGAIN_FIXED and gain[0] > 0
                         and bias_type == mujoco.mjtBias.mjBIAS_AFFINE
                         and bias[0] == 0 and bias[1] == -gain[0] and bias[2] <= 0)
            elif name == 'drive':
                valid = (gain_type == mujoco.mjtGain.mjGAIN_FIXED and gain[0] == 1
                         and bias_type == mujoco.mjtBias.mjBIAS_NONE)
            else:
                valid = (gain_type == mujoco.mjtGain.mjGAIN_AFFINE
                         and gain[0] == 0 and gain[1] == 0 and gain[2] < 0
                         and bias_type == mujoco.mjtBias.mjBIAS_NONE and low == 0 and high == 1)
            if not valid:
                raise ValueError(f'Unsupported actuator semantics for {name}')
            result[name] = (index, low, high, unit)
        return result

    def set_controls(self, names, controls):
        # Reuse atomic complete-vector and finite/range checks, not effort semantics.
        super().set_efforts(names, controls)

    def set_efforts(self, names, efforts):
        raise ValueError('Dreamer requires typed steering/torque/brake controls, not joint efforts')

    def joint_feedback(self):
        names = ('front_left_steer', 'front_right_steer', 'rear_axle_spin')
        positions, velocities = [], []
        for name in names:
            joint = self.model.joint(name)
            positions.append(float(self.data.qpos[joint.qposadr[0]]))
            velocities.append(float(self.data.qvel[joint.dofadr[0]]))
        return names, positions, velocities
