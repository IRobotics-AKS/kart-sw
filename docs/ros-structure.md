# ROS 2 architecture

The same autonomy packages run on a workstation or the Jetson. Launch one set
of adapters for the environment. MuJoCo supplies simulated measurements and
receives simulated commands. On the [physical kart](physical-kart.md), the
Jetson receives MCU measurements over CAN and camera streams from the OAKs.

## ROS package map

This diagram shows **all 12 packages with a `package.xml` under `src/`**.
Arrows follow direct project dependencies from the consuming package to the
package it requires. The diagram covers dependencies between local packages.
External ROS dependencies and separately built firmware are omitted.

```mermaid
flowchart LR
    subgraph launch["src/bringup"]
        SB["sim_bringup"]
        AB["autonomy_bringup"]
        HB["hardware_bringup"]
    end
    subgraph simulation["src/simulation"]
        S["sim_ros"]
    end
    subgraph autonomy["src/autonomy"]
        P["perception"]
        L["localization"]
        T["planning"]
        C["control"]
    end
    subgraph system["src/system"]
        V["vehicle_manager"]
    end
    subgraph common["src/common"]
        I["interfaces"]
        D["description"]
    end
    subgraph hardware["src/hardware"]
        B["mcu_bridge"]
    end
    SB --> S
    AB --> P & L & T & C & V & D & I
    HB --> B
    S & P & L & T & C & V & B --> I
```

`interfaces` defines messages. `description` owns nominal geometry and frames.
Neither is a running node. `sim_ros` wraps the standalone Python package
[sim](../simulation/src/sim/), which stays outside the ROS build.

[mcu_bridge](../src/hardware/mcu_bridge/) is the Jetson-side adapter for
MCU telemetry. Its module and manifest are installable. The CAN receiver and
ROS node remain to be implemented. MCU peripheral drivers belong in firmware.
Devices connected directly to the Jetson can use external ROS drivers.
The initial planner can load a surveyed track without a separate mapping
package. Keep track geometry separate from trajectory generation in `planning`.

## Who chooses the topic source?

For `/kart/sensors/imu/data`, the choice happens when the deployment starts.

| Layer | Simulation | Live target |
| --- | --- | --- |
| Docker Compose selects a service | `simulation` | `hardware` |
| ROS launch selects nodes and configuration | `sim_bringup` starts `sim_bridge` from `sim_ros` | `hardware_bringup` will start the node provided by `mcu_bridge` |
| The adapter publishes `sensor_msgs/Imu` | Synthetic IMU from MuJoCo | MCU sample received over CAN, assuming an MCU-connected IMU |
| Autonomy subscribes | `localization` | `localization` |

The hardware abstraction layer (HAL) is the common ROS contract implemented
by the adapters. The bringup packages configure the nodes that implement it.
Each node creates its own publishers and subscriptions. Launch can change
topic names with namespaces and remappings. If two compatible publishers
share a topic, a subscriber can receive both. ROS has no automatic preference
for simulated or physical data. Enforce one source per measurement at launch
and verify it with [topic inspection](development.md#inspect-the-ros-graph).

### Why use bringup packages?

Each Compose service can run a command directly. Here it runs
`ros2 launch <package> <launch-file>`. The package installs the launch file
and configuration and declares the dependencies needed by that service.
This lets developers use the same launch command outside Docker and build
just one component with `colcon build --packages-up-to <package>`.

A **Docker service** runs a container. A **ROS service** is a request/response
operation such as `/kart/sim/reset`. The launch packages run neither a
permanent routing process nor a server of their own.

| ROS package | Compose service | Launch file and role |
| --- | --- | --- |
| [sim_bringup](../src/bringup/sim_bringup/) | `simulation` | `simulation.launch.py` validates the model, parameter file and clock, then starts `sim_bridge`. |
| [hardware_bringup](../src/bringup/hardware_bringup/) | `hardware` | `hardware.launch.py` reserves configuration for the MCU bridge and direct device drivers. It rejects simulation time and currently blocks startup. |
| [autonomy_bringup](../src/bringup/autonomy_bringup/) | `autonomy` | `autonomy.launch.py` groups perception, localization, planning, control, vehicle management and the robot description. Startup is guarded pending integration. |

## Runtime data flow

Arrows here show the **target message flow**. Repeated names refer to the
same component. In simulation, follow every `sim_ros` path. In live mode,
follow the camera, GNSS and `mcu_bridge` paths instead. The drawing
omits readiness checks on odometry and trajectory for clarity.

```mermaid
flowchart TB
    subgraph inputs["Selected measurement sources"]
        CAM["sim_ros or OAK driver"]
        G["sim_ros or GNSS adapter"]
        MCU["Live MCU with RTOS"] -->|CAN telemetry| F["mcu_bridge"]
        SIM["sim_ros"]
    end
    CAM -->|Images and calibration| P["perception"]
    G -->|GNSS fix| L["localization"]
    F & SIM -->|IMU and encoders| L
    P -.->|Optional visual observations| L
    P -->|Track boundaries and obstacles| T["planning"]
    L -->|localization/odometry| T
    L -->|localization/odometry| C["control"]
    T -->|planning/trajectory| C
    C -->|control/request| V["vehicle_manager"]
    F & SIM -->|Status and brake pressure| V
    V -->|vehicle/command| A{"Deployment selects one"}
    A -->|Simulation| S["sim_ros"]
    A -->|Live| B["mcu_bridge"]
    S --> M["MuJoCo"]
    B -->|Command protocol TBD| U["Live MCU with RTOS"]
```

The diamond represents a launch choice. There is no runtime router.
`control` tracks the trajectory against the latest estimated motion, so it
can update independently of `planning`. A surveyed centerline can supply the
initial track geometry. Perception can later supply observations with a
defined frame and uncertainty.

## Environment selection and supervision

The [deployment matrix](docker-deployment.md#deployment-matrix) maps these
target modes to Compose files. The current local Docker fixture only runs
`sim_bringup`.

| Deployment | Bringup packages | Clock | Command destination |
| --- | --- | --- | --- |
| Workstation simulation | `sim_bringup` and `autonomy_bringup` on workstation | MuJoCo `/clock` | Workstation MuJoCo |
| Distributed simulation | `sim_bringup` on workstation, `autonomy_bringup` on Jetson | Workstation `/clock` | Workstation MuJoCo |
| Live | `hardware_bringup` and `autonomy_bringup` on Jetson | System time | Physical MCU |

`use_sim_time` selects the clock only. Simulation deployments must exclude
the physical bridge and physical command access, including on the Jetson.

### Two finite state machines

| Owner | Decisions | Inputs |
| --- | --- | --- |
| `vehicle_manager` on the autonomy host | ROS readiness, operating state and eligible command source | Fresh estimates, valid trajectory, required sensors, transforms, authorization, controller requests and vehicle status |
| MCU running its RTOS | Physical arming, command acceptance, watchdog and limit enforcement | Local feedback, current session, command freshness and hardware faults |

The proposed ROS sequence is initializing → disarmed → ready → autonomous.
Entering autonomous operation requires explicit authorization and confirmed
arming. Faults inhibit normal requests. Explicit recovery returns to disarmed.
The MCU can reject a request independently. Neither FSM replaces independent
stopping hardware. Simulation needs modeled status to test the manager.

### From MCU measurement to ROS topic

For an MCU-connected IMU, the RTOS driver samples the BNO055 and records
acquisition time. The MCU transmits the sample over CAN. The Jetson bridge
decodes it, converts time and axes, and publishes `sensors/imu/data`.
In simulation, `sim_ros` publishes the same topic. `localization` keeps the
same subscription. The exact MCU sensor assignments remain provisional.

CAN is the planned transport for MCU telemetry. Define frame IDs, encoding,
scales, rates, sequence checks, timestamp conversion and timeout behavior
before implementing the bridge. The command protocol and location of any
low-level loops remain open. CAN frames stay outside autonomy.

Use relative names under a configurable namespace (default `/kart`) and keep `/clock` global.

## Target ROS interfaces

Each row has one active publisher per stream. The selected adapter set consists
of `sim_ros` in simulation or physical drivers and the MCU bridge in live mode.
Define custom messages in [interfaces](../src/common/interfaces/) after agreeing
on their semantics. The table includes proposed topics.

| Relative topic | Publisher → consumers | Payload |
| --- | --- | --- |
| `sensors/imu/data` | IMU adapter → `localization` | `sensor_msgs/Imu`, m/s² and rad/s |
| `sensors/gnss/fix` | GNSS adapter → `localization` | `sensor_msgs/NavSatFix`, degrees, altitude in m and fix status |
| `sensors/encoders/steering` | Feedback adapter → `localization` | Angle in rad, reference and gearing pending |
| `sensors/encoders/drive` | Feedback adapter → `localization` | Angular velocity in rad/s, shaft reference pending |
| `sensors/brake/pressure` | Feedback adapter → `vehicle_manager` | Pressure in Pa, reference and validity pending |
| `sensors/cameras/<role>/color/image_raw` | Camera adapter → `perception` | `sensor_msgs/Image` |
| `sensors/cameras/<role>/color/camera_info` | Camera adapter → `perception` | `sensor_msgs/CameraInfo` matching image, frame and calibration |
| `perception/track_boundaries` | `perception` → `planning` | Timestamped boundary observations |
| `perception/obstacles` | `perception` → `planning` | Obstacle observations with frame and validity |
| `localization/odometry` | `localization` → `planning`, `control`, `vehicle_manager` | `nav_msgs/Odometry`, pose, twist and covariance |
| `planning/trajectory` | `planning` → `control`, `vehicle_manager` | Ordered samples, frame, timing, speed in m/s and expiry |
| `control/request` | `control` → `vehicle_manager` | Requested actuator targets |
| `vehicle/command` | `vehicle_manager` → selected command adapter | Selected targets, generation time, session, sequence and validity duration |
| `vehicle/status` | Selected adapter → `vehicle_manager` | Session, accepted sequence, arming, faults, limiting and feedback validity |

If a separate map provider becomes necessary, reserve `mapping/track` for
track geometry in a declared frame. The initial planner can load surveyed
geometry directly.

Camera roles are `front`, `side_left` and `side_right`. Bind each to a stable
device ID. Define stereo or depth streams separately if needed. The two side
cameras have no established stereo calibration.

**Open command decision.** Agree on steering reference, propulsion quantity
and brake semantics before defining the shared command. A topic remap cannot
convert torque into speed or modeled damping into physical brake pressure.
A future simulation adapter must translate the agreed command explicitly.
The live bridge owns translation to the MCU protocol. No physical speed loop
has been specified.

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
