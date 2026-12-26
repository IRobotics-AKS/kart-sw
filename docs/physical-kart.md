# Top Kart Dreamer hardware architecture

The Dreamer is the team's Autonomous Karting Series kart. The Jetson runs ROS 2
autonomy. The MCU supervises physical actuation in the proposed design. Both
computers are present. The inventory below records project selections and open
choices. Installation, wiring, calibration and rule compliance still require
verification.

## Command and feedback paths

This is a functional diagram. Arrows describe information or actuation flow.
The MCU will support CAN. The Jetson will use CAN for MCU telemetry. Sensor
assignments below are proposed, and GNSS attachment remains open.

```mermaid
flowchart TB
    Cameras["Front and side cameras"] --> J["Jetson Orin Nano Super"]
    G["GNSS · connection TBD"] -.->|Position fixes| J
    I["BNO055 IMU"] --> M["MCU running RTOS"]
    J -->|Command protocol TBD| M
    M -->|CAN measurements and status| J
    M --> D["Drive controller"] --> DM["ME1716 motor"]
    M --> S["Steering controller"] --> SM["Steering motor"]
    M --> B["Brake actuator interface"] --> BA["Linear actuator"]
    E["Steering and drive encoders"] --> M
    P["Brake pressure and actuator position"] --> M
    R["RC receiver"] -.-> M
```

The [ROS architecture](ros-structure.md) defines how these measurements reach
autonomy. RTOS drivers timestamp samples at acquisition. The Jetson package
[`mcu_bridge`](../src/hardware/mcu_bridge/) will translate CAN data into ROS
measurements. OAK image streams go directly to
the Jetson. The CAN interface hardware, bus configuration, message format,
command path and links from the MCU to motor controllers still need definition.

## Compute, sensing and communications

| Component | Role | Integration work |
| --- | --- | --- |
| Jetson Orin Nano Super Developer Kit | Onboard autonomy and ROS interfaces | Record installed JetPack, device mapping, power and cooling |
| MCU | Physical command supervision and actuator communication | Identify board, RTOS, CAN configuration and feedback paths |
| Luxonis OAK-D S2 | Front camera | Select color, stereo or depth streams and calibrate |
| Two Luxonis OAK-1 Lite cameras | Left and right views | Bind serial IDs to sides and measure each transform |
| BNO055 Absolute Orientation IMU Fusion Breakout | Inertial measurements | Confirm wiring, output mode, axes and calibration |
| ArduSimple GNSS RTK Starter Kit | Position fixes | Confirm receiver revision, antenna offset, correction source and fix quality |
| Steering and drive encoders | Proposed steering and drivetrain feedback | Identify sensors, shaft locations, zero points and ratios |
| M3041-000006-500PG pressure sensor (DigiKey) | Brake pressure feedback | Confirm installation, acquisition, units and calibration |
| [RC receiver](https://www.amazon.com/clp/B09STCQCCF) | Radio input | Confirm model, connection, authority and loss-of-signal behavior |
| Ubiquiti equipment | Planned communications equipment | Confirm model, network role and connections |

Earlier kit notes mention a ZED-F9P. Confirm the exact kit
before assuming receiver capabilities. RTK correction delivery remains open.

## Actuation

| Channel | Selected actuator | Controller and feedback decisions |
| --- | --- | --- |
| Propulsion | [ME1716 PMAC motor](https://electricmotorsport.com/me1716-pmac-motor.html) | Choose between [VESC Classic Plus 100V](https://www.vesclabs.com/product/vesc-classic-plus-100v/) and [TRAMPA 75V 300A candidate](https://trampaboards.com/the-most-powerful-vesc-yet-a-vesc-with-300a-75v-perfect-for-electric-vehicles-electric-boats-electric-hydrofoils-industrial-applications-p-25831.html). Confirm gearing and what the drive encoder measures. |
| Steering | [2400 W sensored brushless outrunner](https://www.brushless.com/2400w-outrunner-sensored-brushless-dc-motor) | The [previous VESC candidate](https://www.vesclabs.com/product/vesc-classic-100v/) has been superseded. Identify its replacement and measure the relationship between encoder position and road-wheel angle. |
| Braking | [50 mm electric linear actuator with potentiometer](https://www.electric-linear-actuators.com/products/2-inches-50mm-electric-linear-actuator-electric-cylinder-with-built-in-potentiometer) | Confirm the driver, linkage, position readout and pressure sensing path. |

Actuator position and brake pressure are distinct measurements. Neither alone
establishes stopping distance. The simulator's brake input is a model parameter.
The physical brake command, response and failure behavior remain unresolved.

## Power and independent supervision

The parts list records **240 × 16850 cells**. Confirm the cell designation before
deriving pack specifications. Document the series/parallel layout, BMS,
protection, isolation, distribution and conversion for these loads once known.

- Propulsion controller and motor
- Steering controller and motor
- Brake actuator and its driver
- Jetson, MCU, sensors, receiver and communications equipment

The vehicle manager coordinates readiness on the Jetson. The MCU independently
checks arming, command freshness using its own monotonic clock, and physical
limits. Startup and recovery must leave actuation disarmed. Independent stopping
hardware remains a separate requirement. Document the stop circuit, RC override
authority, fault response and verification procedure when the design is known.
