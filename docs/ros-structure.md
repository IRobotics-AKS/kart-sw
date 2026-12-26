# ROS 2 architecture

One autonomy stack runs against either MuJoCo or the [physical Dreamer](physical-kart.md).
**Deployment chooses the environment. Adapters implement the hardware abstraction
layer (HAL).** Autonomy consumes measurements and requests motion through the same
ROS interfaces in either environment.

## How the environment is selected

At startup, [deployment configuration](docker-deployment.md) selects the services.
ROS launch starts the nodes inside each service. The target combinations are:

| Mode | Workstation | Jetson | ROS time for autonomy | Command destination |
| --- | --- | --- | --- | --- |
| Local simulation | MuJoCo, `sim_ros`, autonomy | Unused | MuJoCo `/clock` | Workstation MuJoCo |
| Distributed simulation | MuJoCo, `sim_ros` | Autonomy only | Workstation `/clock` | Workstation MuJoCo |
| Live | Optional monitoring | Autonomy, `sensor_drivers`, `vehicle_bridge` | System time | Physical MCU |

- [autonomy_bringup](../src/bringup/autonomy_bringup/launch/autonomy.launch.py) owns shared autonomy and vehicle management.
- [sim_bringup](../src/bringup/sim_bringup/launch/simulation.launch.py) starts `sim_bridge` and requires `use_sim_time=true`.
- [hardware_bringup](../src/bringup/hardware_bringup/launch/hardware.launch.py) owns physical integration and rejects simulation time.

Only simulation bringup currently launches a working adapter. Autonomy and
hardware launch files still stop with scaffold errors. The distributed and live
deployments are targets. There is no runtime HAL selector or enforced Jetson
mode lock today.

### How to identify the active source

For example, the estimator subscribes to `sensors/imu/data`. In simulation,
`sim_bridge` publishes it. In live operation, a BNO055 driver or normalization
node would publish it. The estimator has no environment switch.

From a sourced ROS shell in the same deployment, inspect the graph using the
default namespace:

```sh
ros2 node list
ros2 topic info /kart/sensors/imu/data --verbose
ros2 node info /kart/sim_bridge
```

Check the publisher name, namespace, type and QoS. The last command applies
to simulation. Expect one publisher for each required measurement. If both
sources appear, treat the deployment as misconfigured. ROS subscribers can
receive data from both compatible publishers on a shared topic.

Use relative names under a configurable namespace (initially `/kart`). Keep
`/clock` global. Node names help diagnose a running graph. They provide no
authorization. Set `use_sim_time` to choose a time source only.

### Mode isolation requirements

Select a single environment before launch. Keep simulation and live deployments
in separate ROS domains for discovery isolation. Exclude the physical bridge
and actuator device access from both simulation modes. On Jetson, prevent a
previous live deployment from remaining active during simulation. Require a
disarmed restart when changing modes. Never redirect commands automatically
when a publisher disappears.

## Shared autonomy graph

The diagram shows the target flow for one selected environment. Mapping is a
proposed responsibility that can initially be served by surveyed track data.
Boxes describe responsibilities and may span multiple nodes.

```mermaid
flowchart TB
    IO["Selected adapter set"] -->|Camera streams| P["Perception"]
    IO -->|IMU, GNSS and encoders| L["State estimation"]
    P -.->|Optional visual observations| L
    P -->|Track boundaries| M["Mapping"]
    L --> M
    M -->|Track geometry| T["Trajectory generation"]
    P -->|Obstacles| T
    L -->|Estimated pose and velocity| T
    L -->|Estimated pose and velocity| C["Control"]
    T -->|Timed trajectory| C
    C -->|Motion request| V["Vehicle manager"]
    IO -->|Status and brake feedback| V
    V -->|Selected command| IO
```

- **Perception** extracts observations from the front and side cameras. Only
  observations with a defined estimator model feed localization.
- **Localization** estimates pose and velocity. Control consumes this estimate
  directly so it can track a trajectory between planner updates.
- **Mapping and planning** separate track geometry from the desired path and
  speed profile. An initial surveyed centerline can replace online mapping.
- **Control** tracks the trajectory using estimated motion. Keep algorithms
  independent of ROS callbacks, MuJoCo, device SDKs and MCU protocols.
- **Vehicle manager** checks input freshness, calibration, transforms, state
  validity and vehicle feedback before selecting an eligible command source.
  The environment is already fixed by deployment.

## Target ROS interfaces

Each row has one active publisher per stream. The selected adapter set consists
of `sim_ros` in simulation or physical drivers and the MCU bridge in live mode.
Define custom messages in [interfaces](../src/common/interfaces/) after agreeing
on their semantics. The table includes proposed topics.

| Relative topic | Publisher → consumers | Payload |
| --- | --- | --- |
| `sensors/imu/data` | IMU adapter → localization | `sensor_msgs/Imu`, m/s² and rad/s |
| `sensors/gnss/fix` | GNSS adapter → localization | `sensor_msgs/NavSatFix`, degrees, altitude in m and fix status |
| `sensors/encoders/steering` | Feedback adapter → localization | Angle in rad, reference and gearing pending |
| `sensors/encoders/drive` | Feedback adapter → localization | Angular velocity in rad/s, shaft reference pending |
| `sensors/brake/pressure` | Feedback adapter → manager | Pressure in Pa, reference and validity pending |
| `sensors/cameras/<role>/color/image_raw` | Camera adapter → perception | `sensor_msgs/Image` |
| `sensors/cameras/<role>/color/camera_info` | Camera adapter → perception | `sensor_msgs/CameraInfo` matching image, frame and calibration |
| `perception/track_boundaries` | Perception → mapping | Timestamped boundary observations |
| `perception/obstacles` | Perception → planning | Obstacle observations with frame and validity |
| `localization/odometry` | Localization → mapping, planning, control | `nav_msgs/Odometry`, pose, twist and covariance |
| `mapping/track` | Map provider → planning | Track geometry in a declared frame |
| `planning/trajectory` | Planner → control | Ordered samples, frame, timing, speed in m/s and expiry |
| `control/request` | Control → manager | Requested actuator targets |
| `vehicle/command` | Manager → selected command adapter | Selected targets, generation time, session, sequence and validity duration |
| `vehicle/status` | Selected adapter → manager | Session, accepted sequence, arming, faults, limiting and feedback validity |

Camera roles are `front`, `side_left` and `side_right`. Bind each to a stable
device ID. Define stereo or depth streams separately if needed. The two side
cameras have no established stereo calibration.

**Open command decision.** Agree on steering reference, propulsion quantity
and brake semantics before defining the shared command. A topic remap cannot
convert torque into speed or modeled damping into physical brake pressure.
A future simulation adapter must translate the agreed command explicitly.
The live bridge owns translation to the MCU protocol. Neither transport nor a
physical speed loop has been selected.

## Frames, timing and validity

- Use SI units and body axes X forward, Y left, Z up. Optical frames use Z
  forward, X right, Y down. Define the measured `base_link` origin and GNSS
  datum before integrating absolute position.
- Global localization owns `map → odom`. Local estimation owns `odom → base_link`.
  Launch one robot state publisher for the measured vehicle description,
  including `imu_link`, `gnss_link`, camera links and moving joints. Assign
  camera extrinsics once. Simulation truth publishes no estimator transforms.
- Stamp measurements at acquisition. Convert device clocks explicitly and keep
  reception time separate. Preserve covariance, absent fields and fix quality.
  Document required rates and maximum ages from measured operating conditions.
- Start with bounded sensor-data QoS for measurements and reliable, volatile,
  depth-one commands. Reject expired, repeated and wrong-session commands.
  An MCU watchdog uses its own monotonic clock. Replays cannot renew it.
- All simulation consumers follow one `/clock`. Measure wall-clock latency and
  missed deadlines separately. On pause invalidate motion intent. On reset or
  backward time jumps clear queues, reset stateful algorithms and invalidate
  previous sessions. Require fresh inputs and requests before resuming.
- The manager coordinates readiness. The MCU independently supervises physical
  arming and limits. Confirm arming through reported status. Process startup,
  restart and reconnection never authorize motion. Independent stopping
  hardware remains separate.

## What runs today

The [bridge implementation](../src/simulation/sim_ros/sim_ros/bridge_node.py)
publishes synthetic IMU data with unavailable orientation, plus these
simulation-only endpoints. Names are relative except for `/clock`.

| Topic | Direction at bridge | Purpose |
| --- | --- | --- |
| `/clock` | Output | MuJoCo time |
| `sim/session` | Output | Session identity |
| `sim/ground_truth/odometry` | Output | Evaluation only |
| `sim/ideal/odometry` | Optional output | Explicit ideal-state fixture, disabled by default |
| `sim/actuator_feedback` | Dreamer output | Modeled joint positions and velocities |
| `sim/kart_command` | Dreamer input | [SimKartCommand](../src/common/interfaces/msg/SimKartCommand.msg), steering rad, axle torque N·m and normalized model damping |
| `sim/actuator_command` | Alternative fixture input | Direct motor efforts for the test body |

Simulated GNSS, cameras, brake pressure and shared vehicle status are pending.
The [pure pursuit node](../src/autonomy/control/control/pure_pursuit_node.py)
publishes a debug lookahead only. The native viewer's pursuit demo uses ideal
state outside ROS. For the headless bridge see the [workstation runbook](../deploy/README.md)
and [bridge reference](../src/simulation/sim_ros/README.md).
