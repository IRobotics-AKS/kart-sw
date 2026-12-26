# Decisions and open questions

## Jetson and MCU responsibilities (2026-12-26)

Use one `mcu_bridge` package under `src/hardware/`. The MCU will support
CAN for telemetry to the Jetson. RTOS drivers acquire MCU-connected sensors,
and the Jetson adapter will publish their measurements on shared ROS topics.
This keeps device protocols out of autonomy and allows MuJoCo to provide the
same inputs. The ROS `vehicle_manager` FSM coordinates readiness and command
selection. Physical arming and the monotonic watchdog remain with the MCU.

See the [physical connections](physical-kart.md#command-and-feedback-paths)
and the [ROS package map](ros-structure.md#ros-package-map). The hardware
service builds `hardware_bringup`, `mcu_bridge` and `interfaces`. Direct Jetson
devices can use external drivers. CAN decoding and the command path remain open.

## ROS-only simulation integration and branch handoff (2026-11-24)

This branch is scoped to simulation-owned ROS endpoints and the minimal MuJoCo
adapter needed by them. `SimKartCommand` is a separate simulation-only contract
for steering angle, axle torque, and modeled brake input. The existing effort
fixture is preserved. Dreamer publishes synthetic IMU, evaluation truth, and
modeled joint feedback; explicitly enabled ideal odometry is a test fixture, not
sensor fusion. See the [bridge runbook](../src/simulation/sim_ros/README.md).

Control-policy, perception, localization, planning, vehicle-manager, hardware and
MCU/CAN implementations are unchanged. The current pure-pursuit ROS node still
publishes only a debug lookahead: it cannot drive the new command subscriber
without separate controller-interface work. No speed loop is added here. The
previous native pursuit demo remains isolated and is not the ROS control stack.
GNSS/camera measurement simulation is deferred; no placeholder publishers exist.

See the [deployment matrix](docker-deployment.md#deployment-matrix) for current
host assignments and the [ROS package map](ros-structure.md#ros-package-map)
for package availability and dependencies.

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


## Local Mac workstation simulation (2026-11-24)

The user confirmed the real Jetson Orin Nano is on the kart. The current Docker
work is exclusively a portable local workstation workflow, including other team
members' Apple Silicon and Intel Macs. `tools/sim-docker up --headless` selects only
`deploy/compose/workstation-local.yaml`: headless MuJoCo plus the ROS bridge in
one native-architecture CPU container with localhost-only ROS. There is no
connection to the Jetson or physical command path. Jetson live/remote-simulation
configuration remains separate future integration work. See the
[workstation runbook](../deploy/README.md) for setup, commands and scope.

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

Recorded: 2026-10-21; updated: 2026-11-24. The finalized project design now uses
a monorepo. Distinguish architecture decisions, unresolved hardware/version
choices, and implemented/verified software.

## Confirmed user requirements and plans

| Item | Status |
| --- | --- |
| Autonomous Top Kart Dreamer | Project target |
| MuJoCo simulation | Selected by the user |
| Repository layout | Monorepo; supersedes the initial multi-repo requirement |
| Controls separate from simulation | Separate ROS package/library boundaries within the monorepo |
| IMU and GNSS | BNO055 breakout and ArduSimple GNSS RTK Starter Kit with ZED-F9P named in its notes |
| Three cameras | One front OAK-D S2 and two side OAK-1 Lite cameras; Logitech BRIO explicitly excluded |
| Jetson on kart runs autonomy/controls | Jetson Orin Nano Super Developer Kit |
| Google Coral | Optional / undecided; user is unsure it is needed and has no identified workload |
| JetPack 7.x | Planned; exact release not chosen |
| Drive motor controller | Two candidates listed in the [actuation inventory](physical-kart.md#actuation), selection pending |
| Controls on workstation using simulation data | Required |
| Controls on kart's Jetson using simulation data | Required; simulated commands return to MuJoCo |

## Architecture baseline (2026-10-24)

- One repository for shared contracts, MuJoCo, autonomy, hardware integration,
  MCU firmware, and deployment. The current checkout is named `kart-sw`;
  scaffolding did not rename its directory or remote.
- Standalone MuJoCo Python project plus a ROS adapter; production autonomy never
  imports simulator internals or hardware communication protocols.
- Same autonomy source and ROS interfaces across all three required modes.
- Separate simulation, autonomy, hardware, and optional recorder images/services.
- Compose per host, ROS launch inside services, optional systemd for boot.
- Three bringup packages with separate dependency sets so autonomy does not pull
  simulation/hardware dependencies merely to install launch files.
- Physical actuator bridge absent in simulation; real actuators remain disarmed.
- Google Coral is optional and excluded from initial dependencies; BRIO is excluded.

The full target design is in [architecture.md](architecture.md),
[ros-structure.md](ros-structure.md), and [docker-deployment.md](docker-deployment.md).
This finalizes software organization, not unspecified physical actuator behavior.

## Superseded decisions

The 2026-10-21 plan used five repositories and a copyable bringup handoff. The
user subsequently requested a monorepo and a consolidated project setup. Preserve
the logical component boundaries as packages. `handoff/kart-bringup/` is historical
and must not override the current root documents or prompt creation of another repo.

## Recommendations still requiring hardware choices

The kart has an MCU. Its model, RTOS, CAN interface hardware, frame layout,
bitrate and timing remain open. Define command semantics, low-level loop
ownership, physical limits, watchdog durations and stopping behavior before
live integration. The MCU-to-motor-controller links are a separate decision.

## Provisional version baseline

This is the recommendation recorded on 2026-10-21, not an installation lock or
validation result. Recheck compatibility before installing or publishing images.

| Component | Proposed baseline | Qualification |
| --- | --- | --- |
| MuJoCo | `3.16.0` | Pinned in Python metadata; macOS import verified; physics and rendering pending |
| ROS 2 | Jazzy | Keep simulation and Jetson on the same distribution |
| Isaac ROS | `4.6.0` | Optional selected perception packages; not needed by the simulation core |
| JetPack | `7.2` compatibility baseline | User specified only 7.x; hardware/carrier and patch release need confirmation |
| Ubuntu | `24.04` | Target environment for the proposed ROS/Isaac stack |
| Python | `3.12` | Already selected in this scaffold; validate with the chosen ROS environment |

JetPack 7.2.1 was available when discussed, but the cited Isaac ROS 4.6 matrix
explicitly named 7.2. Do not treat the patch release as validated here. Isaac ROS
5.0 / ROS 2 Lyrical was discussed as a newer alternative, not selected. Jazzy/4.6
was recommended partly because the camera stack was unresolved and Luxonis
explicitly documented Jazzy support.

References checked during the discussion:

- [MuJoCo changelog](https://mujoco.readthedocs.io/en/stable/changelog.html)
- [Isaac ROS 4.6 requirements](https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/index.html)
- [Isaac ROS release notes](https://nvidia-isaac-ros.github.io/v/release-5.0/releases/index.html)
- [JetPack downloads](https://developer.nvidia.com/embedded/jetpack/downloads)
- [DepthAI ROS](https://docs.luxonis.com/software-v3/depthai/ros)
- [Previously considered VESC model](https://trampaboards.com/vesc-75v-300a-mkiv--300-each-p-36236.html)
- [VESC CAN protocol and timeout](https://github.com/vedderb/bldc/blob/master/documentation/comm_can.md)
- [ROS clock design](https://design.ros2.org/articles/clock_and_time.html)

## Open questions before finalizing integration

1. Confirm the listed Orin Nano Super Developer Kit's installed configuration,
   storage, power/cooling, and any carrier-board changes.
2. Which exact JetPack image is supported by that hardware?
3. Confirm exact sensor variants/board revisions, interfaces, rates,
   synchronization, calibration, and mounting transforms for the identified
   hardware. Will camera-side inference be used? What is the GNSS correction
   source and delivery path? What Coral variant/workload is intended?
4. How many VESCs are used, and for propulsion, steering, or other actuators?
5. What motors, gear ratios, encoders, steering mechanism, battery/BMS, and
   physical current/voltage limits apply?
6. How will mechanical braking and an independent emergency stop be actuated?
7. Which MCU, CAN configuration and feedback encoding will be used? What is
   the command contract and which low-level loops will run on the MCU?
8. What operating speeds, deadlines, sensor rates, and stopping requirements must
   be met? Determine timeout values from these requirements and measurements.
9. Which workstation OS/architectures/GPUs must support the full stack?
10. Which Isaac ROS packages are actually needed for the chosen perception stack?

## Implementation status

Dependency setup, 2026-10-27: added MuJoCo 3.16.0 to the standalone simulator's
Python dependencies and installed it in the existing repository-level environment.
Import succeeded on macOS ARM64/Python 3.12, and the installed dependency check
passed. ROS, container, physics, and rendering validation remain separate work.
Control update, 2026-11-10: the first executable node landed. `control` now
installs a `pure_pursuit_node` console script that tracks a pre-calculated
route read from a CSV and publishes the selected lookahead point on
`control/debug/lookahead` for inspection. It publishes no actuator command,
because open question 7 below leaves the command boundary undecided, and it
has no parameter defaults, because the kart is unmeasured; it refuses to start
rather than run on plausible numbers. Decision logic lives in `control/
algorithms/` and is covered by tests that need no ROS environment. CI does not
run those tests yet. `geometry_msgs` was added to the external dependency
allowlist in `tools/check_scaffold.py` so the debug path can be published.

Control update, 2026-11-10: the first executable node landed. `control` now
installs a `pure_pursuit_node` console script that tracks a pre-calculated
route read from a CSV and publishes the selected lookahead point on
`control/debug/lookahead` for inspection. It publishes no actuator command,
because open question 7 below leaves the command boundary undecided, and it
has no parameter defaults, because the kart is unmeasured; it refuses to start
rather than run on plausible numbers. Decision logic lives in `control/
algorithms/` and is covered by tests that need no ROS environment. CI does not
run those tests yet. `geometry_msgs` was added to the external dependency
allowlist in `tools/check_scaffold.py` so the debug path can be published.

Layout update, 2026-10-27: the user requested removing the redundant standalone
project directory beneath `simulation/`. Its `pyproject.toml`, assets, tests, and
`src/sim/` now live directly under `simulation/`. The import remains `sim`;
the separate ROS bridge remains in `src/simulation/sim_ros/`. Build commands,
Docker COPY/install paths, CI, and scaffold checks follow the flattened layout.

Naming update, 2026-10-24: the user requested unprefixed component names.
All ROS packages, Python modules, their directories/resources, and corresponding
build/launch/deployment references now use names such as `control`, `interfaces`,
and `sim_ros`. The standalone Python distribution and module are both `sim`.
Compose configuration uses `NAMESPACE` and `REPO_ROOT`. This renames the scaffold
without changing its runtime behavior or component boundaries.

Hardware update, 2026-10-24: the user supplied a parts list and explicitly
excluded its Logitech BRIO entry. The current inventory is in
[physical kart](physical-kart.md). This resolves the previously unknown Jetson and
sensor model names, but does not confirm installation or integration testing.

Scaffold update, 2026-10-24: added the standalone `simulation` Python
package, 13 ROS package skeletons with install metadata, guarded bringup launch
files, four Docker build recipes, four host-specific Compose templates, a
development source-mount override, and configuration/release worksheets. Firmware
has a separate reserved directory. No original root Python files existed to move.

The simulator wheel and eight ROS Python package wheels were built and inspected;
the standalone wheel was installed/imported in a clean Python 3.12 environment.
Static dependency checks and Compose rendering checks pass. ROS/ament/colcon are
not installed locally and the Docker daemon is unavailable, so ROS builds, launch
execution, container builds, and runtime integration are not verified here.

The MuJoCo bridge and simulation-only command message are implemented as described
above. Production shared messages, calibrated description, MCU firmware and
closed-loop autonomy integration remain unimplemented. Autonomy and hardware launch entry points still fail explicitly before starting processes. Live mode exclusion,
readiness, arming, restart policy, and physical device mappings remain future work.
No software candidate has been promoted to a validated release pin. License and
maintainer metadata are explicit placeholders pending project-owner decisions.
The historical handoff remains unchanged and is not a current deployment.

## Maintaining this record

When a decision changes, record the date, new choice, reason, and affected
packages. Deployment pins belong under `deploy/`; shared ROS definitions belong
in `src/common/interfaces/`. Keep documents consistent with the actual
implementation and record verification evidence before calling versions tested.
