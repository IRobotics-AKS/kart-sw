# mcu_bridge

This Jetson-side ROS 2 package is the live adapter for MCU-connected sensors.
It installs package metadata and a Python module. It has no executable,
CAN connection, publishers or actuator command path yet.

The MCU's RTOS drivers sample attached sensors and send timestamped telemetry
over CAN. The bridge will validate and decode frames, convert acquisition
times and units, and publish the shared measurements and vehicle status.
Devices connected directly to the Jetson use their own drivers.

Keep CAN encoding here and in firmware. Define the frame layout, time
conversion, freshness and fault handling before implementing the receiver.
The physical command contract is still open. Simulation-only command types
must never reach the MCU.

Build from the repository root in a configured ROS workspace with
`colcon build --base-paths src --packages-up-to hardware_bringup`.
After sourcing `install/setup.bash`, run `ros2 pkg prefix mcu_bridge` to
verify discovery. Only the live hardware service should include this package.
