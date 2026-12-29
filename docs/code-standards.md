# Code standards

These requirements apply to new and changed code in `kart-sw`. Follow the
[repository map](architecture.md#repository-map) for ownership and the
[ROS contract](ros-structure.md#target-ros-interfaces) for data exchanged
between components. The final section distinguishes automated checks from
review requirements.

## Organize code by responsibility

| Responsibility | Location | Boundary |
| --- | --- | --- |
| Physics, simulated sensors, actuators and scenarios | `simulation/src/sim/` | Keep the core usable without ROS, hardware drivers or firmware. |
| Simulation I/O | `src/simulation/sim_ros/` | Translate snapshots, commands and time. Keep physics in `sim`. |
| Perception, localization, planning and control | `src/autonomy/<package>/` | Consume shared measurements and estimates. Keep MuJoCo, driver SDKs, CAN and MCU protocols outside autonomy. |
| Readiness and command selection | `src/system/vehicle_manager/` | Coordinate the ROS operating state. Leave physical authority with the MCU. |
| MCU integration | `src/hardware/mcu_bridge/` | Decode CAN and normalize MCU data on the Jetson. Isolate transport from decoding so recorded frames can be tested offline. |
| MCU peripheral drivers and supervision | `firmware/vehicle_supervisor/` | Build separately. Keep embedded timing and physical supervision independent of ROS. |
| Custom ROS messages and services | `src/common/interfaces/` | Reuse standard ROS types where their semantics fit. Keep wire formats private to adapters. |
| Nominal geometry and sensor mounts | `src/common/description/` | Record measured values and frame definitions. Validate simulation geometry against them. |
| ROS startup and parameters | `src/bringup/<service>_bringup/` | Configure nodes and remappings. Put algorithms in the packages that own them. |
| Images, device access and host selection | `deploy/` | Keep service selection out of algorithm code. |

A dependency is directional. The native lap demo can call the pure
`control.algorithms` library. The control library must remain usable on a
machine with neither MuJoCo nor ROS installed.

## Structure a Python ROS package

Use a short component name such as `control` or `mcu_bridge`. Match the
directory, manifest, Python distribution, import package and ament resource
marker. Do not add a shared vehicle prefix. Follow the existing
[control package](../src/autonomy/control/) when adding a node.

```text
src/autonomy/control/
├── package.xml                     ROS dependencies and build type
├── setup.py                        Installed resources and console scripts
├── setup.cfg                       ROS executable installation path
├── resource/control                ament index marker
├── control/
│   ├── __init__.py
│   ├── algorithms/                 Decisions independent of ROS callbacks
│   │   ├── __init__.py
│   │   ├── pure_pursuit.py
│   │   ├── route.py
│   │   ├── geometry.py
│   │   └── tracking_step.py
│   └── pure_pursuit_node.py        ROS input, conversion and publication
├── tests/                          Package-level tests
└── README.md                       Purpose, usage, assumptions and status
```

Create submodules when they own distinct behavior. A package with one
conversion function does not need an empty `algorithms/` directory.

### Keep callbacks small

1. **Receive.** The node reads parameters, unpacks ROS messages and obtains
   the current time from the appropriate clock.
2. **Decide.** Pass typed values and configuration to a function or stateful
   object. Pass time explicitly. Return a result with enough information to
   distinguish valid output from refusal.
3. **Publish.** Convert accepted output to the agreed message. Make refusals
   observable. A failed calculation must never refresh the previous command.

For example, [pure_pursuit_node.py](../src/autonomy/control/control/pure_pursuit_node.py)
unpacks odometry. [tracking_step.py](../src/autonomy/control/control/algorithms/tracking_step.py)
checks frame agreement, age and orientation. [pure_pursuit.py](../src/autonomy/control/control/algorithms/pure_pursuit.py)
performs geometric tracking. A change to lookahead selection should be
testable with numeric inputs in [test_pure_pursuit.py](../src/autonomy/control/tests/test_pure_pursuit.py).

Apply the same split to stateful code. Keep state with the object that owns
it, expose a reset operation and make clocks or random seeds injectable
where repeatability matters. Avoid module-level mutable state and device
access at import time.

## Naming and data conventions

- Target Python 3.12 for runtime packages. Use four-space indentation,
  `snake_case` for modules, functions and variables, `PascalCase` for classes
  and ROS message names, and `UPPER_SNAKE_CASE` for constants.
- Type public function inputs and returns. Prefer named records for groups
  of related values. Use a frozen dataclass for an immutable snapshot or
  configuration. Document frame, units, assumptions and failure behavior
  where the type alone cannot convey them.
- Use SI units internally. Name physical quantities with units when the
  context is ambiguous, for example `wheelbase_m`, `speed_mps`, `yaw_rad`
  and `stamp_ns`. Distinguish a road-wheel angle from a motor shaft angle.
- Keep ROS topic names relative to the configured namespace, except global
  names such as `/clock`. Never hardcode `/kart` in reusable nodes. Specify
  frame IDs separately. Use X forward, Y left, Z up for body coordinates
  and the optical convention for camera frames.
- Keep comments focused on assumptions and reasons. When a value depends
  on calibration or a measurement, record its source or leave it required.

## Define interfaces before connecting nodes

For every new or changed stream, update the [ROS interface table](ros-structure.md#target-ros-interfaces)
and its tests. Specify all of the following.

| Question | Required information |
| --- | --- |
| Who owns it? | One active publisher per mode, consumers, topic, message type and transform owner where applicable |
| What does it mean? | Physical reference, frame, units, sign, valid range, uncertainty and unavailable-field behavior |
| When is it valid? | Acquisition clock, conversion to ROS time, expected rate, age budget and handling of future or out-of-order samples |
| How is it delivered? | Compatible QoS, queue depth, reliability, durability and loss behavior |
| What invalidates it? | Pause, reset, clock jump, reconnect, restart and fault handling |

Separate simulated truth, measured data and estimated state. Never substitute
truth for a missing measurement. Missing or invalid feedback must remain
distinguishable from a valid zero. Keep simulated and physical observations
consistent in meaning, including covariance and timestamp conventions.

For a new custom message, add the definition under `interfaces/msg/` and
register it with its dependencies in [CMakeLists.txt](../src/common/interfaces/CMakeLists.txt)
and [package.xml](../src/common/interfaces/package.xml). Regenerate the ROS
bindings through colcon. Never edit generated bindings by hand.

## Configuration, time and actuation

- Keep ROS parameter files beside the owning launch package. Install assets
  with the package that uses them. Resolve installed paths without assuming
  the working directory or a developer's absolute path.
- Validate required parameters, units, bounds, finite values and mutually
  exclusive options before starting. Keep example YAML and model tuning
  separate from measured hardware configuration. Keep credentials outside Git.
- Use ROS time for stamped ROS data and follow `/clock` in simulation.
  Use a monotonic clock for elapsed wall time and physical MCU watchdogs.
  Preserve acquisition time when converting MCU timestamps. Track latency
  separately from simulation time.
- Invalidate stale requests, old sessions, duplicate sequences and expired
  commands. After reset or a backward clock jump, clear cached inputs and
  dependent state. Require fresh data before resuming. A restart or reconnect
  must leave the physical system disarmed.
- Keep `SimActuatorCommand` and `SimKartCommand` exclusive to simulation.
  Never connect a simulation deployment to a physical command path. Define
  steering, propulsion and brake semantics before implementing a shared
  command. Document the owner of any speed loop explicitly.

## Package and test changes

Use `ament_python` as the exported build type for Python ROS packages.
Declare dependencies in `package.xml` and install Python resources and
entry points with setuptools. Use `ament_cmake` for interfaces, description
and bringup as in the existing tree. A package can provide just a library or
configuration. Register an executable only when it has working behavior.

When adding a package, update the relevant bringup dependencies, image copy
list, [scaffold checks](../tools/check_scaffold.py) and
[package diagram](ros-structure.md#ros-package-map) together. Keep vendor
drivers external. Declare standalone simulator dependencies and installed
models in [pyproject.toml](../simulation/pyproject.toml).

| Change | Evidence to include |
| --- | --- |
| Algorithm or conversion | Package tests for nominal inputs, boundaries and invalid inputs. Include a regression case for a bug fix. |
| ROS node or message | Build the affected bringup target. Exercise real ROS publication, subscription, clock and QoS where available. |
| Simulator or model | Native tests for stepping, measurement timing, seeded repeatability and reset. Verify installed assets if they changed. |
| Command or supervision | Test stale input, replay, session changes, loss of feedback and recovery without automatic rearming. |
| Deployment | Render Compose, check package isolation and verify that simulation has no physical command access. |

Keep unit tests near their package, native tests in `simulation/tests/`,
tool tests in `tools/tests/` and cross-package scenarios in `tests/integration/`.
See [development](development.md#repository-checks) for commands.

The automated checks cover selected imports, package layout, dependencies,
image contents and Compose configuration. Reviewers still need to verify
physical meaning, clock choice, fault handling and test coverage. Report
which checks ran, which were skipped and what remains unvalidated.
