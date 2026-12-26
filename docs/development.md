# Development guide

Run commands from the repository root. See the [repository map](architecture.md#repository-map)
and [code standards](code-standards.md) before adding a package. Start with
the [physical kart](physical-kart.md) for device assignments, the
[ROS package map](ros-structure.md#ros-package-map) for software ownership
and the [deployment matrix](docker-deployment.md#deployment-matrix) for
which processes belong on each host.

## Choose a workflow

| Goal | Run | What to expect |
| --- | --- | --- |
| Watch the kart drive | `./tools/sim-docker up` | Native MuJoCo viewer, surveyed track, ideal state and demo speed control. No ROS graph. |
| Test ROS I/O | `./tools/sim-docker up --headless` | Local Docker container with a synthetic test body, `sim_bridge` and `/clock`. No autonomy or hardware. |
| Work on algorithms | [Python checks](#python-checks) | Simulator and control tests without ROS. |
| Build ROS packages | [Scoped ROS build](#scoped-ros-build) | Linux workspace with only the selected dependencies. |

Run `./tools/sim-docker setup-viewer` once if the viewer needs a Python
environment. Close the viewer window to stop it. For Docker, install and
start Docker Desktop or a Linux Docker engine with Compose. The
[workstation runbook](../deploy/README.md) covers setup, model selection
and troubleshooting.

## VS Code on macOS

Open the repository root and select `.venv/bin/python` in **Python: Select
Interpreter**. See [Python checks](#python-checks) for environment setup.
The native interpreter runs MuJoCo and unit tests. Launch files and ROS nodes
run in the Linux ROS environment.

For Pylance completion and import checks, use the Python sources and generated
message definitions from the same Jazzy image as the simulator. With Docker
running, run the following from the repository root. Use a fresh export
directory when upgrading ROS or removing message types to avoid stale files.

```bash
./tools/sim-docker build
mkdir -p .vscode/ros-jazzy
docker run --rm --network none --read-only --tmpfs /tmp --cap-drop ALL \
  "$(./tools/sim-docker config --images)" \
  tar -cf - --exclude='__pycache__' --exclude='*.so' --exclude='*.egg-info' --exclude='*.dist-info' \
  -C /opt/ros/jazzy/lib/python3.12/site-packages . \
  -C /opt/kart/install/interfaces/lib/python3.12/site-packages interfaces \
  | tar -xf - -C .vscode/ros-jazzy --no-same-owner --no-same-permissions
```

Merge these paths into the workspace's `.vscode/settings.json`. Keep any
existing MuJoCo `stubPath` setting.

```json
{
    "python.analysis.extraPaths": [
        "simulation/src",
        "src/autonomy/control",
        "src/autonomy/localization",
        "src/autonomy/perception",
        "src/autonomy/planning",
        "src/hardware/mcu_bridge",
        "src/simulation/sim_ros",
        "src/system/vehicle_manager",
        "tools",
        ".vscode/ros-jazzy"
    ]
}
```

Use **Go to Definition** on `LaunchDescription` in a launch file. It should
resolve to the exported `launch` package. Keep the export local to the
editor. Adding it to the runtime `PYTHONPATH` would mix Linux ROS sources
with the macOS interpreter. Refresh it after rebuilding message definitions.

## Inspect the ROS graph

The headless workflow isolates ROS discovery inside the container. No host
ROS installation is needed. These commands use the default `/kart` namespace.

```bash
./tools/sim-docker up --headless
./tools/sim-docker smoke
./tools/sim-docker exec ros2 node list
./tools/sim-docker exec ros2 node info /kart/sim_bridge
./tools/sim-docker exec ros2 topic info /kart/sensors/imu/data --verbose
./tools/sim-docker exec ros2 topic echo /kart/sensors/imu/data --qos-reliability best_effort --once
```

Expect one IMU publisher, `/kart/sim_bridge`, and one clock source. Check
the message type, namespace and QoS. In a future live graph the IMU publisher
changes to the physical adapter. Receiving both sources on the same stream
is a configuration fault. Node names and clock settings are diagnostic clues
only. Deployment must independently exclude physical actuation in simulation.

```bash
./tools/sim-docker reset
./tools/sim-docker resume
./tools/sim-docker smoke
./tools/sim-docker down
```

Reset leaves the simulation paused with a new command session. Resume before
testing advancing time. The fixture does not reset downstream estimator
or controller state. Rebuild with `up --headless` after source changes.
Run `./tools/sim-docker test` for the isolated core and ROS integration suite.
Consult the [bridge reference](../src/simulation/sim_ros/README.md) for the
separate Dreamer and direct-effort fixtures.

## Python checks

Use Python 3.12. If a suitable environment already exists, reuse it. Otherwise
create one and install the standalone project and control test dependency.

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./simulation pytest
```

With a uv-managed environment, the equivalent install command is
`uv pip install --python .venv/bin/python -e ./simulation pytest`.

```bash
.venv/bin/python -m sim --model demo --duration 0.1
PYTHONPATH=simulation/src:src/autonomy/control .venv/bin/python -m unittest discover -s simulation/tests -v
PYTHONPATH=src/autonomy/control .venv/bin/python -m pytest src/autonomy/control/tests
PYTHONPATH=simulation/src:src/simulation/sim_ros .venv/bin/python -m unittest discover -s src/simulation/sim_ros/tests -v
```

The final command skips ROS-dependent tests without a sourced ROS environment.
The native pursuit tests need the control library on `PYTHONPATH`. If you add
model assets, update [pyproject.toml](../simulation/pyproject.toml) and verify
the installed wheel outside the checkout.

## Scoped ROS build

On a configured Linux host with ROS 2 Jazzy, Python 3.12, colcon and the
required ROS dependencies installed, use a fresh shell. For the simulator:

```bash
source /opt/ros/jazzy/setup.bash
python3.12 -m venv --system-site-packages .venv-ros
source .venv-ros/bin/activate
python -m pip install -e ./simulation
colcon list --base-paths src
colcon build --base-paths src --packages-up-to sim_bringup
source install/setup.bash
ros2 launch sim_bringup simulation.launch.py model:=demo \
  config_file:="$PWD/src/bringup/sim_bringup/config/bridge_demo.yaml"
```

Colcon discovers the ROS packages under `src/`. Install the standalone
simulator separately in the interpreter used by the bridge. Firmware has its
own toolchain. For an autonomy build in a separate ROS shell, install only
its declared dependencies and use:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to autonomy_bringup
source install/setup.bash
ros2 launch autonomy_bringup autonomy.launch.py --show-args
```

To verify the hardware package without attaching devices, use a fresh ROS
shell with the hardware dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to hardware_bringup
source install/setup.bash
ros2 pkg prefix mcu_bridge
ros2 launch hardware_bringup hardware.launch.py --show-args
```

The hardware build includes `interfaces`, `mcu_bridge` and `hardware_bringup`.
The bridge installs a Python module with no executable. Argument discovery
starts no nodes. Autonomy and hardware launch still guard against execution.
The [control node](../src/autonomy/control/README.md) currently consumes
odometry and a CSV route and publishes a debug lookahead only.

## Where changes belong

| Change | Location and requirement |
| --- | --- |
| Physics, modeled sensors or actuators | `simulation/src/sim/`. Keep the core ROS-independent and expose truth separately for evaluation. |
| Simulated ROS messages | `src/simulation/sim_ros/`. Translate measurements, enforce session validity and own `/clock`. |
| Shared message or frame | `src/common/interfaces/` or `src/common/description/`. Record units, frames, timestamps, QoS, validity, reset behavior and publisher ownership in the [ROS contract](ros-structure.md#target-ros-interfaces). |
| Autonomy | `src/autonomy/`. Keep algorithms independent of MuJoCo, driver SDKs, CAN and ROS callbacks. Keep surveyed geometry and trajectory generation separate within `planning`. |
| Readiness and command selection | `src/system/vehicle_manager/`. Test missing inputs, stale data, fault recovery and disarmed restart. |
| Physical integration | [`src/hardware/mcu_bridge/`](../src/hardware/mcu_bridge/) owns the Jetson adapter. Translate CAN samples to ROS using acquisition timestamps. Test units, clock conversion, dropped frames and invalid data before connecting actuators. |
| Embedded code | `firmware/vehicle_supervisor/`. RTOS drivers own MCU-attached sensors. The MCU supervises arming and freshness independently on its monotonic clock. |
| Launch or service selection | `src/bringup/` and `deploy/`. Keep physical drivers and CAN command access out of simulation. |

## Repository checks

```bash
python3 tools/check_workstation_deploy.py
python3 -m unittest discover -s tools/tests -v
python3 tools/check_scaffold.py
python3 tools/check_deploy.py
bash -n deploy/docker/build-workspace.sh
bash -n deploy/docker/entrypoint.sh
```

The Compose checks render configuration without starting services.
`check_scaffold.py` checks package boundaries, imports and syntax.
`check_deploy.py` also compares the sources copied into each image with the
packages required by its launch target.

The scaffold check expects the [12 ROS packages](ros-structure.md#ros-package-map)
and verifies that `mcu_bridge` stays out of simulation and autonomy. The
deployment check requires it in the hardware image only. Python package
manifests declare `ament_python` as the exported build type. Listing it as
a dependency causes `rosdep` resolution to fail.
