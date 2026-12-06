# ROS 2 structure and interface contract

## Simulation ROS boundary (2026-11-24)

Solid simulation endpoints below are implemented; the other subsystem boxes
identify ownership and proposed integration, not runnable nodes on this branch.

```mermaid
flowchart LR
  subgraph Simulation[Simulation ROS integration]
    M[MuJoCo Dreamer] --> S[Synthetic IMU publisher]
    M --> F[Modeled joint feedback publisher]
    M --> T[Evaluation truth publisher]
    M --> I[Optional ideal odometry fixture]
    M --> CLOCK[/clock]
    C[SimKartCommand subscriber and validity gate] --> M
  end
  S -->|sensors/imu/data| L[External sensor fusion]
  F -->|sim/actuator_feedback| L
  CAMERA[Future simulated or physical cameras] --> P[External perception]
  GNSS[Future simulated or physical GNSS] --> L
  P -->|Boundaries and obstacles: contract pending| PLAN[External trajectory provider / planner]
  CENTER[Available centerline initially] --> PLAN
  L -->|localization/odometry| CTRL[Existing control policy]
  L --> PLAN
  PLAN -->|planning/trajectory: contract pending| CTRL
  I -. Explicit test input selection .-> CTRL
  CTRL -. Command output not implemented .-> SELECT[External command selection / adapter]
  SELECT -->|sim/kart_command in simulation| C
  SELECT -. Physical deployment only .-> HW[Future physical actuator bridge]
  HW <-. CAN candidate; protocol undecided .-> MCU[MCU with independent monotonic watchdog]
  MCU --> ACT[Physical actuators]
  STOP[Independent stopping hardware] --> ACT
  T --> E[Evaluation / recording]
  L --> E
```

| Stream | Publisher → subscriber | Status / contract |
| --- | --- | --- |
| `/clock` | MuJoCo bridge → simulation participants | Clock; reliable, volatile, depth 1 |
| `sensors/imu/data` | Bridge → fusion | Imu; sensor-data QoS; synthetic noise, no orientation estimate |
| `sim/ground_truth/odometry` | Bridge → evaluation | Odometry; sensor-data QoS; never silently fed back |
| `sim/ideal/odometry` | Explicit fixture → test consumer | Odometry; reliable, volatile, depth 1; off by default |
| `sim/actuator_feedback` | Dreamer bridge → test/fusion consumers | JointState; sensor-data QoS; modeled joint positions/velocities |
| `sim/kart_command` | External test/command source → Dreamer bridge | SimKartCommand; reliable, volatile, depth 1 |
| `sim/actuator_command` | Test effort source → effort fixture | Existing SimActuatorCommand; mutually exclusive with Dreamer adapter |
| Camera/GNSS measurements | Future sensor models/drivers → perception/fusion | Not implemented by this change |
| Perception outputs | Perception → mapping/planning | External work; custom message contracts not invented here |
| `localization/odometry` | Fusion → policy/planning | External nav_msgs/Odometry; bridge does not own estimator TF |
| `planning/trajectory`, `control/request`, `vehicle/command`, `vehicle/status` | Planning/control/manager/physical integration | Production contracts remain pending |

The bridge implements no perception/fusion subscribers just to expose topic names.
Runtime details, units, frames, parameters, reset behavior and CLI commands are
in the [bridge runbook](../src/simulation/sim_ros/README.md). Physical MCU transport
and supervision remain independent. The [Docker handoff](docker-deployment.md)
records the next branch's scope and unresolved dependencies.


## Native kart viewer and track demo (2026-11-24)

The workstation launcher now defaults to a native MuJoCo viewer with the merged
Dreamer kart and Purdue RTK world (`simulation/worlds/track_world.xml`). It derives
a centerline from the surveyed edges and runs the shared pure-pursuit library
for repeated laps. This explicitly uses ideal MuJoCo truth and a simulation-only
proportional axle-torque speed loop; it is not the ROS estimator/controller/manager
pipeline. Model parameters remain unvalidated for physical operation. The native
process uses MuJoCo time and wall-clock pacing, publishes no ROS topics, and
starts no hardware path. `tools/sim-docker up --headless` retains the original
Docker ROS bridge fixture with `/clock`; Docker CLI commands still target only
`workstation-local.yaml`. See [run instructions](../deploy/README.md).


## Implemented simulation bridge (2026-11-24)

The user requested a runnable simulation bridge and explicitly selected a
separate simulation-only actuator input. `simulation/src/sim/runtime.py` now
loads/steps/resets MuJoCo with a packaged synthetic test body. `sim_ros` publishes
`/clock`, IMU and evaluation truth, and accepts bounded direct motor efforts on
`sim/actuator_command` using `interfaces/msg/SimActuatorCommand`. These test-only
commands are never published on `vehicle/command` and do not settle the physical
actuator boundary. The demo is not a calibrated kart or a speed-controlled plant.

Simulation bringup now launches the bridge with an explicit model/config; autonomy
and hardware bringup remain guarded. GNSS, cameras, estimated state, production
commands/status, the vehicle manager, kart geometry and physical integration are
still pending. See [bridge runbook](../src/simulation/sim_ros/README.md) for commands,
frames, QoS, simulation/wall timing, validity, pause/reset and verification limits.

Updated: 2026-11-24. Runtime contract targets for the monorepo. All 13 packages
have installation metadata. The bridge and debug pure-pursuit node are implemented;
production interfaces in the target topic table remain proposed. The current
simulation-only command topic is specified in the bridge runbook.

## Local workstation transport

`tools/sim-docker up --headless` runs the simulator/bridge and ROS CLI in the same container,
with localhost-only discovery and no external network. This is local workstation
simulation, not a workstation-to-Jetson ROS graph. See [setup](../deploy/README.md).

## Packages and runtime responsibilities

| Package | Responsibility / expected runtime |
| --- | --- |
| `interfaces` | Custom trajectory, command, status, and services; no running node |
| `description` | URDF/Xacro, nominal dimensions, frames, RViz configuration; robot_state_publisher launched once |
| `sim_ros` | Simulation adapter: measurements/status/clock, command input, reset |
| `perception` | Perception integration and output normalization; selected vendor/Isaac nodes |
| `localization` | Sensor fusion and local/global pose estimation; reuse maintained estimators where appropriate |
| `planning` | Trajectory generation; initially a fixed-trajectory test publisher |
| `control` | Trajectory tracking and actuator-request generation |
| `sensor_drivers` | Driver integration/configuration and required adapters for OAK, BNO055, GNSS |
| `vehicle_bridge` | Jetson ROS to MCU protocol conversion; no planning or sensor fusion |
| `vehicle_manager` | Readiness, command source selection, arm/disarm coordination |
| `autonomy_bringup` | Launch autonomy, manager, and one robot description publisher |
| `sim_bringup` | Launch MuJoCo adapter and simulation configuration |
| `hardware_bringup` | Launch physical sensor integration and MCU bridge |

Each ROS package has `package.xml` and appropriate ament build/install metadata.
Use `ament_cmake` for ROS interface generation. Select C++ or Python per executable;
keep launch/configuration declarative and keep the control algorithm testable
outside ROS. Do not introduce fake package files without implementing installation.

The three bringup packages use explicit dependency sets. A deployment is composed
at the service layer; there is no mandatory all-components bringup dependency.
Firmware is outside the ROS build. Vendor repositories remain external dependencies.

## Namespaces and data sources

Use relative topic names in nodes and a configurable vehicle namespace, initially
`/kart`. Do not hardcode `/kart` in libraries. Fixed camera namespaces are
`front`, `side_left`, and `side_right`; bind each to a configured serial/MX ID,
not discovery order. Which physical side unit gets each ID remains to be measured.

Use exactly one measurement source and vehicle-command consumer per deployment:
physical drivers/bridge or simulation. `/clock` is the simulation time source.
For one-kart deployments use standard TF topics; explicit frame-ID prefixes and
TF remapping are required if multiple vehicles share a ROS graph. A ROS namespace
does not automatically prefix frame IDs.

| Relative topic (unless prefixed with /) | Type / contract | Live publisher | Simulation publisher |
| --- | --- | --- | --- |
| `sensors/imu/data` | `sensor_msgs/msg/Imu` | BNO055 integration | MuJoCo sensor model |
| `sensors/gnss/fix` | `sensor_msgs/msg/NavSatFix` | GNSS driver | MuJoCo GNSS model |
| `sensors/cameras/front/color/image_raw` | `sensor_msgs/msg/Image` | DepthAI driver | MuJoCo camera renderer |
| `sensors/cameras/front/color/camera_info` | `sensor_msgs/msg/CameraInfo` | DepthAI calibration | Matching virtual calibration |
| `sensors/cameras/side_left/color/image_raw` | `sensor_msgs/msg/Image` | DepthAI driver | MuJoCo camera renderer |
| `sensors/cameras/side_left/color/camera_info` | `sensor_msgs/msg/CameraInfo` | DepthAI calibration | Matching virtual calibration |
| `sensors/cameras/side_right/color/image_raw` | `sensor_msgs/msg/Image` | DepthAI driver | MuJoCo camera renderer |
| `sensors/cameras/side_right/color/camera_info` | `sensor_msgs/msg/CameraInfo` | DepthAI calibration | Matching virtual calibration |
| `vehicle/status` | Proposed `interfaces/msg/VehicleStatus` | MCU bridge | Simulated supervisor/actuators |
| `localization/odometry` | `nav_msgs/msg/Odometry` | Local estimator | Same estimator |
| `planning/trajectory` | Proposed `interfaces/msg/Trajectory` | Planner | Same planner or explicit test source |
| `control/request` | Proposed `interfaces/msg/ActuatorCommand` | Controller | Same controller |
| `vehicle/command` | Same actuator contract | Vehicle manager | Same vehicle manager |
| `sim/ground_truth/odometry` | `nav_msgs/msg/Odometry`, evaluation only | Absent | MuJoCo truth |
| `/clock` | `rosgraph_msgs/msg/Clock` | Absent | MuJoCo adapter |

Depth, stereo images, camera IMU, detections, magnetic-field data, and GNSS quality
status are enabled only when consumed and their exact contracts are defined. The
front OAK-D S2 can motivate depth/stereo pipelines; do not assign stereo depth to
an individual OAK-1 Lite or assume independent side cameras form a synchronized
stereo pair. Side-camera calibration and overlap are not yet established.

## Contract details before message implementation

- Trajectory: reference frame, start timestamp, ordered samples, pose/curvature
  representation, speed, timing, and expiration. A visualization path alone does
  not carry the complete control contract.
- ActuatorCommand: generation timestamp, session/sequence identifiers, bounded
  validity, operating intent, and explicit actuator fields/units. Final fields
  depend on whether the real boundary is current, torque, throttle/brake, or speed.
  Do not implement multiple ambiguous command modes without an explicit contract.
- VehicleStatus: MCU session/uptime, last accepted command sequence, arm/fault
  state, feedback validity, available measured steering/drive/brake feedback,
  active limiting, and diagnostics. Do not invent unavailable measurements.
- Distinguish measurement time from host reception time. Document cross-clock
  conversion for MCU/sensors; never treat MCU uptime as ROS epoch time.
- BNO055 fused orientation and gravity-compensated outputs require explicit
  estimator conventions and realistic covariance; they are not independent truth.
- GNSS must define geographic origin/altitude conventions and fix/correction
  quality. An RTK-capable kit does not guarantee continuous RTK-fixed measurements.
- Camera images, intrinsics, frame IDs, and synchronization must agree. Simulated
  perception inputs need realistic preprocessing and do not guarantee real-world
  visual performance.

Topics carry streams. Services handle bounded operations such as arm/disarm
requests and simulation reset. An accepted arm request is not proof of arming;
confirm the MCU's reported state. Actions may represent future long-running
missions. Continuous drive commands are not services/actions.

## Frames and publisher ownership

```text
map
  odom
    base_link
      imu_link
      gnss_link
      camera_front_link
        camera_front_color_optical_frame
      camera_side_left_link
        camera_side_left_color_optical_frame
      camera_side_right_link
        camera_side_right_color_optical_frame
      ... actual moving wheel/steering joints
```

- Local estimator owns `odom -> base_link`; global localization owns `map -> odom`.
  Disable competing TF output from other odometry sources.
- `autonomy_bringup` launches robot_state_publisher once; description and
  measured/simulated joint states provide internal transforms. Assign one owner
  for camera extrinsics; disable duplicate driver transforms if description owns them.
- Decide the physical `base_link` reference point from the kart geometry and use
  it consistently in control, simulation, and calibration.
- Use SI units and body X-forward/Y-left/Z-up; optical frames use Z-forward,
  X-right/Y-down. Convert vendor conventions at the adapter boundary.
- MuJoCo truth does not publish estimator-owned TF edges.

## Timing, QoS, and readiness

Simulation participants, including those on the Jetson, use `use_sim_time=true`.
Live nodes use real time. Simulation resets must clear old commands and relevant
queues, reset estimator/controller state, and invalidate prior arm sessions.
Document coordinated pause/reset behavior before relying on repeatable tests.
Ordinary distributed ROS communication is not deterministic lockstep stepping.

Start sensors with bounded queues and compatible sensor-data QoS where suitable.
Use reliable, volatile, shallow command queues as an initial configuration, with
explicit validity checks at the manager/bridge/MCU. Measure behavior under loss;
QoS alone does not enforce a motor stop or prove freshness. Do not replay retained
motion commands. Repeated stale commands must not refresh an MCU watchdog.

Choose concrete rates, queue depths, timeout budgets, and deadline thresholds
from measured compute/network/actuator behavior; these are not hardware-independent
constants. Track wall-clock latency and missed deadlines during Jetson tests.

The manager checks fresh required inputs, calibration/transforms, valid state,
selected source, and vehicle feedback. The MCU retains final physical arming and
watchdog authority. Startup and restart leave the vehicle disarmed. Missing inputs
or faults must lead to defined behavior; the final brake/stop policy awaits hardware.

## Launch interfaces

- `autonomy_bringup/autonomy.launch.py`: common stack; arguments include
  namespace, `use_sim_time`, configuration path, perception enablement, and
  planner versus explicit test-trajectory selection.
- `sim_bringup/simulation.launch.py`: model/scenario, sensor configuration,
  noise seed, timestep, rendering, and real-time pacing; no physical device path.
- `hardware_bringup/hardware.launch.py`: device mapping, calibration, GNSS
  correction settings, MCU transport, and live operation; reject simulation time
  for the physical actuator bridge.

The three launch files install through ament_cmake. Simulation bringup now
launches `sim_bridge` with an explicit model/configuration. Autonomy and hardware
execution still raise scaffold errors before starting processes. Simulation requires
`use_sim_time=true`; hardware rejects it. Autonomy declares both clock modes.
No robot_state_publisher is launched until measured geometry is implemented.

Python runtime packages install namespaces and package resources; `control`
additionally installs the `pure_pursuit_node` console script, which tracks a
route and publishes `control/debug/lookahead` but no actuator command. `interfaces` generates the simulation-only `SimActuatorCommand`; production
message definitions remain pending. The geometry
example is an unmeasured worksheet, not runtime configuration. See
[development.md](development.md) for build and validation instructions.

## References

- [ROS coordinate frames](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst)
- [ROS units and axes](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst)
- [ROS QoS](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)
- [ROS time](https://design.ros2.org/articles/clock_and_time.html)
