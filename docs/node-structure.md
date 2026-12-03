# Kart ROS node structure

Source: kart-sw `sim-init` docs (`docs/ros-structure.md`, `docs/architecture.md`) + AKS BoM. 2026-12-02.
Status: ✅ works · ~ partial/debug · ❌ empty/missing

## Real kart

```
OAK-D S2, OAK-1 ×2 ─> perception ─────────────┐
BNO055 ──> sensor_drivers ── imu ────────────>├─> localization ─odom─> planning ─traj─> control
ZED-F9P ─> sensor_drivers ── gnss ───────────>│                                           │ control/request
encoders ──────────────────── wheel speed ───┘                                            v
RC receiver ──────────────────────────────────────────────────────────────────────> vehicle_manager
                                                                                          │ vehicle/command
                                                                                          v
                                                                                   vehicle_bridge
                                                                                          v
                                        MCU ──> drive VESC · steer VESC · brake actuator
                                         └─ pot, pressure, e-stop, BMS ──> vehicle/status
```

## Sim

The sim replaces both ends of the chain. The middle is the same code.

```
sim_ros (MuJoCo) ─ imu, /clock, ground_truth ─> localization ─> planning ─> control ─> vehicle_manager
      ^                                                                                     │
      └──── sim/actuator_command (raw torques, temporary) ◄──── not connected ─────────────┘
```

## Nodes

| Node | In | Out | Hardware | Status |
|---|---|---|---|---|
| sim_ros | sim/actuator_command | imu, /clock, ground_truth | — | ✅ (demo box) |
| sensor_drivers | devices | sensors/imu/data, gnss/fix | BNO055, ZED-F9P | ❌ |
| camera drivers | devices | cameras/{front,side_left,side_right}/… | OAK-D S2, OAK-1 ×2 | ❌ (use depthai-ros) |
| perception | camera images | detections/track edges | — | ❌ |
| localization | imu, gnss, wheel speed | localization/odometry | — | ❌ |
| planning | odometry | planning/trajectory | — | ❌ |
| control | odometry, trajectory | control/request | — | ~ pure pursuit, debug only |
| vehicle_manager | control/request, RC | vehicle/command | FS2A receiver, e-stop | ❌ |
| vehicle_bridge | vehicle/command | MCU serial/CAN, vehicle/status | MCU, VESCs | ❌ |
| MCU firmware | bridge | motors, brake | VESCs, brake actuator, pot, pressure sensor | ❌ |

## Blockers

- Issue #3: the command format (torque/speed/throttle?) and whether the Jetson commands the VESCs directly or through the MCU. Everything after control waits on it.
- Messages not defined yet: ActuatorCommand, VehicleStatus, Trajectory.
- Sim is missing: cameras, GNSS, brakes, pressure sensor, encoders, steering/drive motors, RC, e-stop.

## How to plan nodes

1. Follow the data: sense → perceive → localize → plan → control → actuate.
2. One driver node per device. Publish standard messages (sensor_msgs/Imu, NavSatFix).
3. Define each topic first: name, type, rate, frame. That's what makes sim and real swappable.
4. Reuse existing packages: depthai-ros, ublox, robot_localization, vesc driver.
5. Put a safety layer (vehicle_manager) between autonomy and the motors.
6. Build one slice end to end first: ground_truth → pure pursuit → sim motors. Then swap in real pieces.
7. Check it live: `rqt_graph`, `ros2 topic list`, `ros2 topic echo`.
