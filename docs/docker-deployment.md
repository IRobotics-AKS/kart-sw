# Docker deployment

Use the [workstation runbook](../deploy/README.md) to run the simulator.
Use this guide to choose a deployment, identify which software runs on each
host and review what still blocks a live deployment.

**The working Docker workflow is the isolated workstation ROS bridge.**
`./tools/sim-docker up --headless` selects it. Plain `up` starts the native
MuJoCo viewer outside Docker and ROS. Its ideal state feedback and demo
speed loop are separate from the ROS controller.

## Deployment matrix

Each [Compose file](../deploy/compose/) describes one host. Only the first
row runs today. For distributed simulation, pair `simulator-server.yaml`
with `jetson-sim.yaml`.

| Compose file | Host | Default services | ROS time | Command destination |
| --- | --- | --- | --- | --- |
| [workstation-local.yaml](../deploy/compose/workstation-local.yaml) | Developer workstation | `simulation` | Publishes `/clock` | MuJoCo test input |
| [workstation-sim.yaml](../deploy/compose/workstation-sim.yaml) | Linux workstation | `simulation`, `autonomy` | Local `/clock` | Local MuJoCo |
| [simulator-server.yaml](../deploy/compose/simulator-server.yaml) | Distributed simulation, workstation | `simulation` | Publishes `/clock` | Workstation MuJoCo |
| [jetson-sim.yaml](../deploy/compose/jetson-sim.yaml) | Distributed simulation, Jetson | `autonomy` | Follows workstation `/clock` | Workstation MuJoCo |
| [kart-live.yaml](../deploy/compose/kart-live.yaml) | Physical kart, Jetson | `autonomy`, `hardware` | System time | MCU through live bridge |

The workstation wrapper never selects a Jetson or live template. The four
templates additionally define an optional `recording` profile. Today it runs
`ros2 bag --help`. Select topics, clock, storage location and retention before
using it for recording.

## Images and ROS packages

Compose selects services. ROS launch selects nodes inside a service. A package
can provide library code, messages, configuration or multiple executables.
See the [package map](ros-structure.md#ros-package-map) for exact dependencies.

| Image recipe | Launch package | Contents and responsibilities |
| --- | --- | --- |
| [simulation](../deploy/docker/simulation.Dockerfile) | `sim_bringup` | Installs Python `sim` and its assets separately, then builds `interfaces`, `sim_ros` and bringup. Owns MuJoCo, synthetic measurements, simulation commands and `/clock`. |
| [autonomy](../deploy/docker/autonomy.Dockerfile) | `autonomy_bringup` | `interfaces`, `description`, `perception`, `localization`, `planning`, `control` and `vehicle_manager`. Same source in all three target modes. |
| [hardware](../deploy/docker/hardware.Dockerfile) | `hardware_bringup` | Builds `mcu_bridge` and `interfaces` for live use. CAN decoding and direct Jetson driver integration are pending. |
| [recorder](../deploy/docker/recorder.Dockerfile) | None | ROS bag tooling and `interfaces`. No command authority. |

The MCU runs its own RTOS and firmware outside Docker. The Jetson host owns
JetPack, kernel and device support, the container runtime and network interfaces.
An arm64 workstation image alone provides no evidence of Jetson compatibility.

### Current blockers

- The local Compose file supplies a demo model and parameter file. The two
  simulation templates still lack those required launch arguments.
- `autonomy_bringup` and `hardware_bringup` stop before launching nodes.
  The shared command/status path and both supervision FSMs remain pending.
- The [MCU bridge](../src/hardware/mcu_bridge/) is installed only in the
  hardware image. It has no running node, CAN receiver or actuator interface.
  Neither the simulation nor the autonomy service depends on it.
- The templates have no configured physical device mappings, enforced Jetson
  mode lock, validated cross-host communication or boot service.

## Simulation isolation and time

**Local bridge.** The container uses loopback only, local ROS discovery, a
read-only filesystem and temporary writable storage. It has no physical device
mounts, host networking or automatic restart. Run ROS CLI commands inside it
using `./tools/sim-docker exec`. The health check accepts a paused clock
heartbeat. The smoke check expects advancing time, IMU, truth and session data.

**Distributed simulation.** Use matching revisions and interfaces, the same
simulation ROS domain, compatible DDS configuration and one clock publisher.
Start each host separately. The Jetson must wait for valid simulation time
and fresh inputs. On disconnect or reset invalidate outstanding commands.
Measure wall-clock latency and missed deadlines separately from simulation time.

**On the Jetson.** Prevent live and simulation deployments from running
concurrently. Keep the MCU disarmed and exclude the hardware service and
physical command access during simulation. Separate ROS domains help isolate
discovery. The templates use host networking, which can expose host network
interfaces including CAN. Verify effective access restrictions before
deploying on the Jetson. Omitting a device mount alone is insufficient.

## Live integration and recovery

1. Configure the Jetson CAN interface and verify the MCU telemetry contract,
   timestamp conversion, units, sequence handling and stale-data detection.
   Restrict physical I/O to the live hardware service. The command protocol
   and physical limits remain open in the [hardware design](physical-kart.md).
2. Bind cameras to stable identifiers. Mount measured calibration and device
   configuration read-only. Keep GNSS correction credentials outside images
   and Git. Confirm one publisher per measurement and one command destination.
3. Start disarmed with `use_sim_time=false`. The `vehicle_manager` FSM evaluates
   readiness and command eligibility. The MCU independently enforces physical
   arming and command freshness using its monotonic clock.
4. Surface critical node exits to supervision. Test faults, link loss, clock
   discontinuities and restarts. A restart invalidates the previous session
   and must never rearm. Verify independent stopping hardware separately.

## Build and verification

See [development checks](development.md#repository-checks) and the
[image build guide](../deploy/docker/README.md). Use the repository root as
build context and copy only the packages needed by each service. Pin validated
base images by digest and record the source revision, target architecture,
firmware revision and configuration alongside release images. The
[development override](../deploy/compose/development.override.yaml) mounts
source read-only for `workstation-sim` or `simulator-server`. Rebuild to change
the installed overlay.

### Recorded workstation results

On 2026-11-24 the local synthetic fixture passed 21 tests each on Linux arm64
and emulated amd64 under Docker Desktop on Apple Silicon. Smoke checks covered
clock, measurements, session and pause/reset/resume. The later Dreamer bridge
update passed 15 ROS bridge/command tests and 12 core tests on arm64. Two
native pursuit tests were skipped in that image. The Dreamer smoke run
checked command acceptance and joint feedback and required explicit container
cleanup. That update was not rerun on amd64. These historical results cover
neither Jetson deployment nor physical actuation.
