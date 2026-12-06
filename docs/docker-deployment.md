# Docker deployment design

## ROS-only simulation integration and branch handoff (2026-11-24)

Verification: built the updated image natively on Apple Silicon (Linux arm64).
All 15 bridge/command tests passed with real ROS; 12 core simulation tests passed.
Two native pursuit-demo tests were explicitly skipped because the simulation
image does not include the control package. The installed Dreamer launch passed
clock/IMU/truth/session smoke checks, accepted the finite `send_kart` test burst,
and published joint feedback. The temporary smoke shell needed explicit container
stop during cleanup after its checks passed. No Intel/amd64 rebuild was run for
this change. Scaffold and Compose configuration checks passed.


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

**Resume on the Docker branch:** read AGENTS.md and these architecture/ROS/deployment
records, then inspect the implemented interfaces. Implement scenario config and
service orchestration separately: simulator + ROS adapter, shared autonomy image,
optional recording, and a native viewer that displays streamed state rather than
running another simulation. Plan a separate Jetson launch script for autonomy and
physical adapters, gated on actually implemented hardware/configuration. Never
launch physical actuator services in simulation. MCU transport may be CAN but is
not selected or implemented here. Preserve the independent MCU watchdog/stopping
boundary; container startup does not authorize motion.

Initially assume an available centerline, but keep track geometry separate from
trajectory generation so future time-optimal planning and track discovery can
replace it. Do not implement random-track generation until its pending PR is
reviewed/merged. New sensor models, estimators, planner and controller output are
external dependencies, not completed work. Save this documentation with the ROS
commit and branch from/merge that commit before starting Docker integration.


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


## Native viewer verification (2026-11-24)

On this Apple Silicon Mac, the native viewer launched through the workstation
wrapper and ran an eight-second timed GUI smoke successfully. A 330-second
headless integration test completed two Purdue track laps with maximum
cross-track error below 1 m, then verified reset and renewed motion. Twelve
simulation tests and five wrapper tests passed. The combined control/simulation
pytest run passed all 85 tests (plus 12 subtests); an OpenGL scene preview confirmed
the kart, surveyed edges and centerline render together. Compose isolation, deployment
templates, and scaffold checks passed. Native Intel Mac/Linux GUI runs and new
remote CI runs have not been performed. The Docker image was not rebuilt for
this native viewer change; the earlier Docker results below remain historical.

## Local Mac workstation simulation (2026-11-24)

The user confirmed the real Jetson Orin Nano is on the kart. The current Docker
work is exclusively a portable local workstation workflow, including other team
members' Apple Silicon and Intel Macs. `tools/sim-docker up --headless` selects only
`deploy/compose/workstation-local.yaml`: headless MuJoCo plus the ROS bridge in
one native-architecture CPU container with localhost-only ROS. There is no
connection to the Jetson or physical command path. Jetson live/remote-simulation
configuration remains separate future integration work. See the
[workstation runbook](../deploy/README.md) for setup, commands and scope.

## Workstation verification (2026-11-24)

On this Apple Silicon Mac with Docker Desktop Engine 29.8.2 / Compose 5.5.1:

- Built the pinned-base image natively for Linux arm64 and under emulation for
  Linux amd64; both installed MuJoCo and built all three simulation ROS packages.
- On each architecture, all 21 core/command/real ROS integration tests passed
  with no ROS skips. The installed demo asset also ran outside the source tree.
- Both launched containers became healthy and passed checks for advancing clock,
  IMU, evaluation truth and session data. The demo sender and pause/reset/resume
  services ran successfully; the second smoke check passed after reset/resume.
  Validation containers were then stopped and removed.
- Four wrapper tests passed (alternate working directory, spaces in checkout
  paths, literal argument handling, daemon failure and reset sequencing).
  Compose isolation and existing deployment-template checks passed.

Actual Intel Mac hardware and other teammates' workstations have not been tested
here. The native amd64/arm64 GitHub Actions matrix is added but has not run remotely.
GUI rendering and Jetson/live deployment are not validated by these checks.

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

Updated: 2026-11-24. The local workstation image has been built and its headless
ROS/MuJoCo runtime tested on Docker Desktop for Apple Silicon. The other Dockerfiles
and distributed/live Compose files remain target templates. No Jetson deployment
or boot unit has been implemented or validated.
See [architecture.md](architecture.md) and [ROS structure](ros-structure.md).

## Host and image responsibilities

The Jetson host provides its supported JetPack/Linux kernel, NVIDIA drivers and
container runtime, networking, udev/device setup, and power/cooling configuration.
The containers provide compatible ROS/userspace libraries and installed project
packages. Containers do not replace the Jetson kernel or provide real-time safety.
MCU and VESC firmware run on their devices, outside Docker.

Use native Linux for full integration. A workstation without a supported NVIDIA
GPU can run suitable CPU-only control/localization tests, but cannot be assumed
to run Isaac ROS GPU perception. macOS can run native MuJoCo development; Docker
Desktop is not equivalent to the Jetson GPU/device environment.

## Images and services

| Service | Packages / contents | Host/device needs |
| --- | --- | --- |
| `simulation` | Standalone MuJoCo library/assets; interfaces; sim adapter; sim bringup | Workstation; rendering backend as configured; no actuator devices |
| `autonomy` | Interfaces, description, perception, localization, planning, control, manager, autonomy bringup | Workstation or Jetson; NVIDIA runtime/GPU if accelerated perception is enabled |
| `hardware` | Interfaces, vendor sensor drivers/integration, MCU bridge, hardware bringup | Jetson; only required USB/serial/I2C/CAN access according to actual wiring |
| `recorder` (optional) | ROS bag tooling and custom message definitions | Either host; persistent bounded recording storage |

The OAK devices may run compatible inference onboard. Start with Jetson-side
perception or an explicitly selected OAK pipeline and benchmark before splitting
high-rate processing into more containers. Coral and BRIO are not image dependencies.
The simulator and hardware both implement the same ROS measurement/status/command
boundary; they are not started together for one kart deployment.

## Target files

```text
deploy/
  docker/
    simulation.Dockerfile
    autonomy.Dockerfile
    hardware.Dockerfile
    recorder.Dockerfile
  compose/
    workstation-sim.yaml
    simulator-server.yaml
    jetson-sim.yaml
    kart-live.yaml
    development.override.yaml
  config/
    middleware/                  DDS configuration per validated transport
    releases/                    Source commit, image digests, firmware/config versions
  systemd/
    kart.service
```

Use root build context with an explicit `.dockerignore` and selective COPY steps.
Exclude `.git`, virtual environments, build/install/log trees, datasets, recordings,
secrets, and historical handoff files from build context. Copy only each image's
source/dependencies in the final image; compiler and development tools can remain
in separate build stages or a development target.

## Operating-mode composition

| Compose file | Host | Services | Clock / command destination |
| --- | --- | --- | --- |
| `workstation-sim.yaml` | Workstation | simulation, autonomy, optional recorder | MuJoCo `/clock`; commands to MuJoCo |
| `simulator-server.yaml` | Workstation | simulation, optional recorder | Publishes `/clock`; consumes Jetson commands |
| `jetson-sim.yaml` | Jetson | autonomy, optional recorder | Subscribes to workstation `/clock`; commands to MuJoCo |
| `kart-live.yaml` | Jetson | autonomy, hardware, optional recorder | Real time; commands to MCU |

For remote simulation run simulator-server and jetson-sim separately on their
respective hosts. Standard Compose does not schedule a deployment across hosts.
Use the same source revision and compatible configuration on both. Do not rely on
cross-host `depends_on`; autonomy waits for valid inputs and remains inactive
until they arrive. A network interruption must invalidate commands appropriately.

Use separate deployment files, not an easily mis-set single `real_hardware` flag.
Simulation files must not include the hardware service. Enforce an operational
single-mode lock/selection on the Jetson to avoid a stale live deployment running
alongside a simulation deployment. Starting simulation does not automatically stop
an independently launched live stack. Preserve physical disarming during tests.

## Builds and pins

Build `amd64` workstation and `arm64` Jetson variants from the same Git revision
where needed, using appropriate base images. Not every architecture supports
identical GPU libraries. A CPU-only test variant may omit optional perception but
must not be claimed to validate the complete GPU pipeline.

Use the selected ROS distribution consistently. Pin MuJoCo and other Python
libraries. Record NVIDIA base image/runtime compatibility and use image digests
for release deployment. Do not invent registry URLs or unverified NVIDIA image
tags. Record firmware revision and relevant configuration/calibration versions
alongside images; one Git commit does not capture externally changed device state.

The simulation image installs `simulation` and its assets explicitly,
then builds `sim_bringup` and its ROS dependencies. Autonomy and hardware
images build their own bringup packages and recursive dependencies. Example build
selection for the current package skeletons:

```sh
colcon build --base-paths src --packages-up-to autonomy_bringup
```

See [colcon package selection](https://colcon.readthedocs.io/en/released/reference/package-selection-arguments.html).
Dependency installation must also be scoped; installing dependencies for every
package in the repo can reintroduce MuJoCo/drivers into an unrelated image.

## Networking and device access

For initial native-Linux integration use host networking with a documented DDS
implementation/configuration, correct network interface selection, and explicit
firewall/discovery settings. No port mapping is needed with host networking.
Verify cross-container transport/shared-memory behavior; if necessary configure
UDP-only transport initially rather than assuming shared IPC works automatically.
Do not enable host IPC or privileged mode without an identified requirement.

Use the same ROS domain within one deployment and distinct domains for independent
live/simulation tests. Domain IDs are discovery separation, not authorization.
Host networking shares interfaces, including potential CAN interfaces; Docker
service separation alone is not a physical actuation security boundary. Restrict
capabilities/network access as needed and keep the physical MCU disarmed in
simulation. Only deploy the real bridge in the live configuration.

Use stable device identities: OAK serial/MX IDs, persistent serial symlinks, and
explicit CAN interface configuration. Do not bind roles to USB enumeration order.
Some USB devices re-enumerate during initialization; validate required device
mappings/udev rules with actual hardware. Decide BNO055 and GNSS transport from
wiring rather than assuming every sensor is USB. Keep GNSS correction credentials
outside Git and images.

## Runtime configuration and recovery

Mount calibration and runtime configuration read-only. Write bags/logs to
persistent storage with retention and resource limits. Do not compile, download
packages, or flash firmware on routine container startup.

Use ROS launch to manage the nodes inside a service and arrange for critical
child-process failure to be visible to supervision. A container can remain alive
when a critical node has exited. Health checks assess readiness and data freshness,
not just process existence. Compose health checks can gate startup, but an unhealthy
flag by itself does not automatically restart a container.

Set bounded shutdown behavior so launch receives termination signals. Define
restart policies explicitly; a restart invalidates the prior control session and
must not rearm. Optional systemd boot integration starts only the selected live
Compose deployment after host prerequisites; it starts software, not motion.
The manager and MCU enforce readiness/arming independently of container recovery.

## Validation before deployment

- Validate rendered Compose configuration and ensure each mode has the expected
  services, image architecture, clock configuration, and device access.
- Build clean images and smoke-test each installed launch/package entry point.
- Verify sensor and TF ownership, compatible QoS, and the command destination.
- Test command expiration, disconnect/reconnect, child-node failure, reset/time
  jumps, and prevention of automatic rearming.
- Benchmark Jetson RAM, CPU/GPU, USB bandwidth, end-to-end latency, and storage I/O
  with all selected camera streams. Docker does not create extra hardware capacity.
- Verify physical stop behavior separately on the actual system under the agreed
  test procedure. A successful MuJoCo run does not establish real stopping behavior.

## References

- [Isaac ROS 4.6 environment and Docker setup](https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/index.html)
- [Compose startup and health checks](https://docs.docker.com/compose/how-tos/startup-order/)
- [Docker host networking](https://docs.docker.com/engine/network/drivers/host/)
