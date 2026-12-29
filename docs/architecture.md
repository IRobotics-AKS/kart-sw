# Repository architecture

`kart-sw` contains the software for the [Top Kart Dreamer](physical-kart.md).
The design goal is to run one autonomy stack against either MuJoCo or the
physical kart. The choice of environment belongs in deployment and launch.
A controller should be able to track an estimated pose without knowing which
device or simulator produced the measurements.

| If you need to… | Start here |
| --- | --- |
| Find the owner of a change | [Repository map](#repository-map) |
| Add or modify code | [Code standards](code-standards.md) |
| Trace a topic or package dependency | [ROS architecture](ros-structure.md) |
| Build, run or test locally | [Development guide](development.md) |
| Choose services and hosts | [Docker deployment](docker-deployment.md) |
| Check hardware choices and open questions | [Physical kart](physical-kart.md) and [decisions](decisions.md) |

## Repository map

Three parts have separate builds. Python packaging installs the MuJoCo project,
colcon builds the 12 ROS packages under `src/`, and the MCU firmware has a
reserved project directory for its own toolchain. Docker images assemble the
software each host needs.

```text
kart-sw/
├── simulation/                     Standalone Python project
│   ├── pyproject.toml              Dependencies and installed assets
│   ├── src/sim/                    MuJoCo runtime, sensor models and demos
│   ├── models/dreamer/             Kart MJCF and meshes
│   ├── worlds/                     Track geometry
│   ├── config/                     Simulation configuration notes
│   └── tests/                      Native simulator tests
├── src/                            ROS 2 workspace
│   ├── common/
│   │   ├── interfaces/             Custom messages and service definitions
│   │   └── description/            Vehicle geometry, frames and visualization
│   ├── autonomy/
│   │   ├── perception/             Camera observations
│   │   ├── localization/           Sensor fusion and state estimation
│   │   ├── planning/               Track representation and trajectories
│   │   └── control/                Trajectory tracking
│   ├── system/
│   │   └── vehicle_manager/        Readiness and command selection
│   ├── simulation/
│   │   └── sim_ros/                MuJoCo adapter and simulation clock
│   ├── hardware/
│   │   └── mcu_bridge/             Jetson adapter for MCU telemetry
│   └── bringup/                    Launch files and ROS parameters
│       ├── autonomy_bringup/
│       ├── sim_bringup/
│       └── hardware_bringup/
├── firmware/vehicle_supervisor/    MCU firmware project
├── deploy/
│   ├── docker/                     Image recipes and entrypoints
│   ├── compose/                    Services for each host and operating mode
│   ├── config/                     Middleware, version and release records
│   └── systemd/                    Reserved for Jetson boot integration
├── tools/                          Workstation launcher, checks and test helpers
├── tests/integration/              Cross-package test plan
├── .github/workflows/              Continuous integration
└── docs/                           Architecture, contracts and development guides
```

The tree shows ownership. Some directories contain only a manifest, an
example or a design note. Keep the checkout name and its remote intact.
`handoff/kart-bringup/` and its archives describe a superseded multi-repository
plan. `COLCON_IGNORE` excludes the standalone simulator, firmware and handoff
from ROS discovery.

## What works today

| Area | Implemented | Still open |
| --- | --- | --- |
| [MuJoCo](../simulation/) | Synthetic body, Dreamer model, surveyed track, synthetic IMU and native pursuit demo | Calibration against the physical kart, camera and GNSS simulation |
| [ROS simulation](../src/simulation/sim_ros/) | `sim_bridge`, `/clock`, IMU, evaluation truth, pause/reset, simulation-only inputs and Dreamer joint feedback | Shared vehicle command/status integration |
| [Autonomy](../src/autonomy/) | Pure pursuit library and a ROS node that reads a CSV route and publishes `control/debug/lookahead` | Perception, state estimation, online planning and controller command publication |
| [Shared packages](../src/common/) | `SimActuatorCommand` and `SimKartCommand` plus a geometry worksheet | Measured description, shared trajectory, command and status contracts |
| [Vehicle management](../src/system/vehicle_manager/) and [hardware](../src/hardware/mcu_bridge/) | Installable packages and guarded launch entry points in bringup | ROS readiness logic, CAN decoding, physical commands and [MCU firmware](../firmware/vehicle_supervisor/) |

There are two working workstation entry points. `./tools/sim-docker up` opens
the native viewer with explicit ideal state feedback and a demo speed loop.
`./tools/sim-docker up --headless` starts an isolated Docker ROS bridge with
the synthetic body by default. Neither runs the complete autonomy stack.
See the [workstation runbook](../deploy/README.md).

## How the parts fit together

The diagram shows the target runtime. Only one environment supplies measurements
and receives commands for a kart. Arrows represent data flow across components.

```mermaid
flowchart TB
    subgraph env["Select one environment at deployment"]
        SIM["MuJoCo and sim_ros"]
        HW["MCU via mcu_bridge and direct Jetson drivers"]
    end
    SIM -->|Simulated measurements| IN["Shared ROS measurements"]
    HW -->|Physical measurements| IN
    IN --> P["perception"]
    IN --> L["localization"]
    P --> T["planning"]
    L --> T
    L --> C["control"]
    T --> C
    C -->|Request| V["vehicle_manager"]
    V -->|Simulation only| SIM
    V -->|Live only| HW
```

The [ROS package map](ros-structure.md#ros-package-map) shows the build
dependencies. The [runtime graph](ros-structure.md#runtime-data-flow) shows
topics, feedback and the two levels of supervision.

### Simulation and hardware adapters

The standalone [simulation runtime](../simulation/src/sim/runtime.py) steps
MuJoCo and produces snapshots. [sim_ros](../src/simulation/sim_ros/) converts
those snapshots into ROS messages and translates simulation commands back to
the model. Truth belongs to evaluation. The optional ideal odometry fixture
must be selected explicitly.

On the physical kart, RTOS drivers will acquire MCU-connected measurements.
The Jetson's [mcu_bridge](../src/hardware/mcu_bridge/) will decode CAN
telemetry and publish measurements with the same ROS conventions. Devices
connected directly to the Jetson, such as the OAK cameras, can use vendor
drivers. The MCU command protocol and low-level control responsibilities
remain open.

### Autonomy and supervision

Perception extracts observations. Localization estimates motion. Planning
uses track geometry and estimated state to generate a trajectory. Control
consumes both the trajectory and the latest estimated motion. A surveyed
centerline can supply the initial geometry independently of how planning
calculates a speed profile.

The `vehicle_manager` finite state machine coordinates readiness and selects
eligible requests. The MCU independently supervises physical arming, limits
and command freshness using a monotonic clock. Independent stopping hardware
has its own responsibility. A process restart never grants permission to move.

### Builds, launch and deployment

Each service uses a bringup package as its colcon build target and ROS launch
entry point. The launch files select nodes, parameters, namespaces and topic
remappings. The adapters implement the shared hardware abstraction layer.
Compose chooses which services run together.

| Target mode | Workstation | Jetson | Command destination |
| --- | --- | --- | --- |
| Local ROS simulation | `sim_bringup` and `autonomy_bringup` | Unused | Workstation MuJoCo |
| Distributed simulation | `sim_bringup` | `autonomy_bringup` | Workstation MuJoCo |
| Physical driving | Optional monitoring | `hardware_bringup` and `autonomy_bringup` | Physical MCU |

Simulation follows one `/clock`, including when autonomy runs on the Jetson.
The physical bridge and actuator access must be absent in both simulation
modes. The [deployment matrix](docker-deployment.md#deployment-matrix) lists
the corresponding Compose files and current launch limitations.
