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

## Topics

All topics are relative to the `/kart` namespace unless they start with `/`. "Proposed" = message not defined yet.

| Topic | Type | Real publisher | Sim publisher | Used by | Status |
|---|---|---|---|---|---|
| `sensors/imu/data` | sensor_msgs/Imu | BNO055 driver | sim_ros | localization | sim ✅ · real ❌ |
| `sensors/gnss/fix` | sensor_msgs/NavSatFix | ZED-F9P driver | MuJoCo GNSS model | localization | ❌ |
| `sensors/cameras/front/color/image_raw` | sensor_msgs/Image | DepthAI (OAK-D S2) | MuJoCo camera | perception | ❌ |
| `sensors/cameras/front/color/camera_info` | sensor_msgs/CameraInfo | DepthAI calibration | virtual calibration | perception | ❌ |
| `sensors/cameras/side_left/color/image_raw` (+ `camera_info`) | Image / CameraInfo | DepthAI (OAK-1 Lite) | MuJoCo camera | perception | ❌ |
| `sensors/cameras/side_right/color/image_raw` (+ `camera_info`) | Image / CameraInfo | DepthAI (OAK-1 Lite) | MuJoCo camera | perception | ❌ |
| `localization/odometry` | nav_msgs/Odometry | localization | same | planning, control | ❌ |
| `planning/trajectory` | Trajectory (proposed) | planning | same | control | ❌ |
| `control/request` | ActuatorCommand (proposed) | control | same | vehicle_manager | ❌ |
| `vehicle/command` | ActuatorCommand (proposed) | vehicle_manager | same | vehicle_bridge / sim | ❌ |
| `vehicle/status` | VehicleStatus (proposed) | vehicle_bridge (from MCU) | simulated | vehicle_manager | ❌ |
| `/clock` | rosgraph_msgs/Clock | — | sim_ros | every node (sim time) | ✅ |
| `sim/ground_truth/odometry` | nav_msgs/Odometry | — | sim_ros | grading only | ✅ |
| `sim/actuator_command` | interfaces/SimActuatorCommand | — | sent by test tools, read by sim_ros | sim_ros | ✅ temporary |
| `sim/session` | std_msgs/String | — | sim_ros | sim command senders | ✅ |

Services: `sim/pause` (std_srvs/SetBool) and `sim/reset` (std_srvs/Trigger) ✅. Arm/disarm is planned ❌.
Not on any list yet: wheel speed (encoders), brake pressure, battery (BMS), RC input.
Debug only: control's pure pursuit currently publishes a lookahead `Path` for visualization.

## Perception (proposed)

A design proposal, not a team decision.

```
OAK-D S2 ─┐                 ┌─> edge_detector (front) ──┐
OAK-1 L ──┼─> camera drivers┼─> edge_detector (left)  ──┼─> track_builder ─> perception/track ─────> planning
OAK-1 R ──┘  (depthai-ros)  └─> edge_detector (right) ──┘        ^
                │                                                └── localization/odometry
                └─ front depth / on-camera NN ─> obstacle_detector ─> perception/obstacles ──> planning
```

| Node | In | Out | Runs on |
|---|---|---|---|
| camera drivers ×3 | — | `sensors/cameras/<cam>/color/image_raw`, `camera_info` (+ front depth) | Jetson (depthai-ros) |
| edge_detector ×3 (one program, three copies) | that camera's image + camera_info | `perception/<cam>/edges`: ground edge points in `base_link` (PointCloud2) | Jetson |
| obstacle_detector | front image + depth | `perception/obstacles` (vision_msgs/Detection3DArray) | OAK-D's AI chip + thin node on the Jetson |
| track_builder | 3 edge topics + odometry | `perception/track`: left/right boundaries + centerline (custom msg) | Jetson |

- edge_detector: finds edges in its image and uses the camera mount (TF) to turn pixels into ground points.
- track_builder: merges all three cameras and uses odometry to keep points lined up as the kart moves.
- Planning reads only `perception/track` and `perception/obstacles`, never images.
- Sim: MuJoCo renders the images, and the same nodes run on them. Until perception works, the sim can publish the true edges on `perception/track`.
- Open: what the edges look like (lines/cones/barriers), classical CV or a neural net, whether there are obstacles, and the `perception/track` message.
- Build order: front camera + classical edges in the sim → side cameras + track_builder → obstacles.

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
