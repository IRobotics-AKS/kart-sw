# kart-sw

Monorepo for the autonomous Top Kart Dreamer: a ROS-independent MuJoCo core,
ROS 2 packages, separate MCU firmware, and deployment templates.

A MuJoCo runtime and ROS bridge now run a synthetic test body, publish clock/IMU/
truth, and accept simulation-only joint efforts. See the [bridge runbook](src/simulation/sim_ros/README.md)
for build and launch commands. Calibrated kart dynamics, production command
contracts, autonomy integration and firmware remain pending. Autonomy/hardware
launch are still guarded. The native kart lap demo below uses ideal simulator
feedback; it does not validate the full autonomy stack.

## Run the workstation simulator

With the local Python/MuJoCo environment ready, run from the repository root:

```bash
./tools/sim-docker up
# Close the viewer or press Ctrl-C to stop.
```

This opens the native MuJoCo viewer and drives the Dreamer kart around the Purdue
surveyed track using shared pure pursuit with explicit ideal simulator feedback.
Run `./tools/sim-docker setup-viewer` once if Python/MuJoCo is not installed in a
local environment. The original Docker ROS bridge is available with
`./tools/sim-docker up --headless`. See the [workstation runbook](deploy/README.md).

## Layout

| Directory | Responsibility |
| --- | --- |
| `simulation/` | Standalone MuJoCo runtime and synthetic bridge test model |
| `src/common/` | Shared ROS interface and vehicle-description skeletons |
| `src/simulation/` | ROS adapter for the standalone simulator |
| `src/autonomy/` | Perception, localization, planning, and control |
| `src/hardware/` | [`mcu_bridge`](src/hardware/mcu_bridge/) package for Jetson integration, CAN runtime pending |
| `src/system/` | Vehicle readiness and command selection |
| `src/bringup/` | Separate autonomy, simulation, and hardware launch packages |
| `firmware/vehicle_supervisor/` | Future MCU project with its own toolchain |
| `deploy/` | Docker recipes, per-host Compose templates, release worksheets |
| `tools/`, `tests/integration/` | Scaffold checks and future integration tests |

## Check the scaffold

```sh
python3 tools/check_scaffold.py
python3 tools/check_deploy.py  # requires Docker Compose; no daemon needed
```

Python packages target Python 3.12. The checks themselves work with Python 3.9+.
See [development.md](docs/development.md) for standalone installation, scoped
colcon builds, test commands and hardware package discovery.
The [CI workflow](.github/workflows/scaffold.yml) runs structure, Compose, and
standalone packaging checks.

## Project context

- [Repository architecture and ownership](docs/architecture.md)
- [Code structure and review standards](docs/code-standards.md)
- [Development and VS Code setup](docs/development.md)
- [ROS interfaces, frames, timing, and launch contracts](docs/ros-structure.md)
- [Deployment design](docs/docker-deployment.md)
- [Hardware inventory and unresolved integration details](docs/physical-kart.md)
- [Decisions and version candidates](docs/decisions.md)
- [Agent instructions](AGENTS.md)

The historical [handoff](handoff/kart-bringup/README.md) and zip archives are retained
for context. The root documents supersede their earlier multi-repo plan. Software
versions remain candidates; maintainer email and license metadata are explicit
placeholders until the project owner selects them.
